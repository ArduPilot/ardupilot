-- QuadPlane.ServoFailDetect fixture: run the applet with its real bindings,
-- but allow the test to withhold callbacks while CAN telemetry keeps arriving.
-- SCR_USER1: 0 normal, 1 pause for five seconds then resume, 2 pause indefinitely,
-- 3 measure the position update rate seen by the applet.
local file = assert(io.open("scripts/modules/ServoFailDetect.lua", "r"))
local source = file:read("a")
file:close()
-- Exercise commissioned behaviour on the simulator's mirrored outputs.
local changes
source, changes = source:gsub("local REPORT_ONLY = true", "local REPORT_ONLY = false")
assert(changes == 1)
-- Count distinct position timestamps on the applet's own reads. A separate
-- poll here could see a newer report or run faster than the applet.
local env = setmetatable({}, {__index = _ENV})
local last_stamp, count = {}, {[14] = 0, [15] = 0}
local function get_telem(_, slot)
    local sample = servo_telem:get_telem(slot)
    if sample and sample:measured_position() then
        local stamp = sample:last_position_ms()
        if last_stamp[slot] and stamp ~= last_stamp[slot] then
            count[slot] = count[slot] + 1
        end
        last_stamp[slot] = stamp
    end
    return sample
end
local rate_start
local applet_update, delay = assert(load(source, "ServoFailDetect", "t", env))()
local stage_param = Parameter("SCR_USER1")
local gap_start
local resumed = false
local saw_circuit_only = false

local function update()
    local stage = stage_param:get()
    if stage == 3 and not rate_start then
        rate_start = millis()
        env.servo_telem = {get_telem = get_telem}
    end
    if stage == 2 then
        return update, delay
    end
    if stage == 1 then
        gap_start = gap_start or millis()
        if (millis() - gap_start):tofloat() < 5000 then
            return update, delay
        end
    else
        gap_start = nil
        resumed = false
    end

    if not saw_circuit_only then
        local sample = servo_telem:get_telem(14)
        if sample and sample:voltage() == 24 and sample:measured_position() and
           (sample:last_update_ms() - sample:last_position_ms()):tofloat() > 1000 then
            saw_circuit_only = true
            gcs:send_text(6, "SFD test: circuit updates without position")
        end
    end
    local before = SRV_Channels:get_output_pwm_chan(10)
    applet_update, delay = applet_update()
    if rate_start and count then
        local elapsed = (millis() - rate_start):tofloat()
        if elapsed >= 3000 then
            local left, right = count[14] * 1000 / elapsed, count[15] * 1000 / elapsed
            -- Allow for asynchronous CAN delivery and Lua scheduling jitter.
            local rates = string.format("position rates %.1f %.1f Hz", left, right)
            assert(left >= 35 and right >= 35, "low " .. rates)
            gcs:send_text(6, "SFD test: " .. rates)
            env.servo_telem = servo_telem
            count = nil
        end
    end
    if stage == 1 and not resumed then
        -- A timeout-zero release still writes its PWM argument. Catch a
        -- shutdown pulse here, before the main loop can overwrite it.
        local after = SRV_Channels:get_output_pwm_chan(10)
        assert(before > 1000 and after == before, "expired override reapplied shutdown PWM")
        gcs:send_text(6, "SFD test: resumed without shutdown pulse")
        resumed = true
    end
    return update, delay
end

return update, delay
