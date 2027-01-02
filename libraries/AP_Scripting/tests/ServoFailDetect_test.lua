-- Run in ArduPilot Lua via QuadPlane.ServoFailDetectRegression.
-- Simulated inputs make scheduling and fault cases deterministic; timestamps
-- use the firmware's uint32_t binding, including across millis() rollover.

local applet = "scripts/modules/ServoFailDetect.lua"
local file = assert(io.open(applet, "r"))
local applet_source = file:read("a")
file:close()
local override_ms = 120
local status_period_ms = 20 -- Phoenix actuator Status at 50 Hz
local function no_data() return nil end

local function new_sim(parameters, config, options)
    options = options or {}
    local sim = {
        now = uint32_t(0), armed = true, safety = false, vtol = true, assisted = false,
        legacy = options.legacy,
        params = {
            Q_M_PWM_MIN = 1000, Q_TILT_MASK = 20,
            Q_TILT_ENABLE = 1, Q_TILT_TYPE = 2, Q_M_PWM_TYPE = 0,
            Q_TILT_RATE_UP = 80, Q_TILT_RATE_DN = 16, Q_TILT_YAW_ANGLE = 15, Q_TILT_MAX = 75,
            Q_TILT_FIX_ANGLE = 0, Q_TILT_FIX_GAIN = 0, Q_TILT_WING_FLAP = 0,
            SERVO15_REVERSED = 0, SERVO16_REVERSED = 0,
            SERVO11_REVERSED = 0, SERVO13_REVERSED = 0,
            SERVO15_FUNCTION = 75, SERVO16_FUNCTION = 76,
            SERVO11_FUNCTION = 35, SERVO13_FUNCTION = 37,
            SERVO15_MIN = 1000, SERVO15_MAX = 2000,
            SERVO16_MIN = 1000, SERVO16_MAX = 2000,
        },
        pwm = {[11] = 1100, [13] = 1100, [15] = 1000, [16] = 1000},
        position = {[15] = -57.5, [16] = -57.5},
        telem = {}, overrides = {}, expiries = 0, writes = 0, cuts = {}, logs = {}, messages = {},
    }
    for k, v in pairs(parameters or {}) do
        sim.params[k] = v
    end

    local function expire_overrides()
        for channel, start_ms in pairs(sim.overrides) do
            if (sim.now - start_ms):tofloat() >= override_ms then
                sim.overrides[channel] = nil
                sim.pwm[channel] = 1100
                sim.expiries = sim.expiries + 1
            end
        end
    end

    local env = setmetatable({}, {__index = _ENV})
    function env.millis() return sim.now end
    function env.Parameter(name)
        assert(sim.params[name] ~= nil, "missing parameter " .. name)
        return {get = function ()
            if name == "Q_M_PWM_MIN" and sim.stall_in_shutdown_pwm then
                sim.now = sim.now + sim.stall_in_shutdown_pwm
                sim.stall_in_shutdown_pwm = nil
            end
            return sim.params[name]
        end}
    end
    env.param = {
        get = function (_, name) return sim.params[name] end,
    }
    env.arming = {
        is_armed = function () return sim.armed end,
        get_aux_auth_id = function () return 0 end,
        set_aux_auth_failed = function (_, id, reason)
            assert(id == 0)
            sim.prearm = reason
        end,
        set_aux_auth_passed = function (_, id)
            assert(id == 0)
            sim.prearm = true
        end,
    }
    env.quadplane = {
        in_vtol_mode = function () return sim.vtol end,
        in_assisted_flight = function () return sim.assisted end,
    }
    env.gcs = {send_text = function (_, _severity, message) sim.messages[#sim.messages + 1] = message end}
    env.logger = {write = function (_, name, _labels, _format, ...)
        local values = {...}
        if name == "SCHK" then
            sim.logs[values[3] + 1] = {expected = values[4], connected = values[5], state = values[6],
                                      ambiguous = values[7], evidence = values[8]}
        end
        -- Simulate descheduling midway through a callback.
        if sim.stall_in_log then
            sim.now = sim.now + sim.stall_in_log
            sim.stall_in_log = nil
        end
    end}
    env.servo_telem = {get_telem = function (_, channel)
        local output_channel = channel + 1
        if sim.on_telem_get ~= nil then sim:on_telem_get(output_channel) end
        return sim.telem[output_channel]
    end}
    env.SRV_Channels = {
        get_output_scaled = function (_, fn)
            assert(fn == 41)
            local base = sim.base_tilt or (sim.pwm[15] + sim.pwm[16]) * 0.5 - 1000
            local yaw = sim.params.Q_TILT_YAW_ANGLE
            return (base * (90 + yaw + sim.params.Q_TILT_FIX_ANGLE) - yaw * 1000) / 90
        end,
        get_safety_state = function () return sim.safety end,
        get_output_pwm_chan = function (_, channel)
            expire_overrides()
            return sim.pwm[channel + 1]
        end,
        set_output_pwm_chan_timeout = function (_, channel, pwm, timeout)
            assert(not options.report_only, "report-only mode wrote a motor output")
            if sim.stall_in_write then
                sim.now = sim.now + sim.stall_in_write
                sim.stall_in_write = nil
            end
            sim.writes = sim.writes + 1
            channel = channel + 1
            expire_overrides()
            -- The firmware writes PWM even when timeout is zero.
            sim.pwm[channel] = pwm
            if timeout == 0 then
                sim.overrides[channel] = nil
            else
                assert(timeout == override_ms and pwm == sim.params.Q_M_PWM_MIN)
                for c in pairs(sim.overrides) do
                    assert(c == channel, "overlapping motor shutdowns")
                end
                local previous = sim.cuts[#sim.cuts]
                if previous and previous.channel ~= channel then
                    assert((sim.now - previous.time):tofloat() >= 2 * override_ms, "switched sides too soon")
                end
                sim.overrides[channel] = sim.now
                sim.cuts[#sim.cuts + 1] = {channel = channel, time = sim.now}
            end
        end,
    }

    local source = applet_source
    if not options.report_only then
        local changes
        source, changes = source:gsub("local REPORT_ONLY = true", "local REPORT_ONLY = false")
        assert(changes == 1)
    end
    if config then
        local rows = {"local servo_config = {"}
        for _, row in ipairs(config) do
            rows[#rows + 1] = string.format("{%s, %q, %s, %s, %s},", tostring(row[1]), row[2],
                                           tostring(row[3]), tostring(row[4]), tostring(row[5]))
        end
        rows[#rows + 1] = "}"
        local replacements
        source, replacements = source:gsub("local servo_config = %b{}", function () return table.concat(rows, "\n") end)
        assert(replacements == 1)
    end
    local update = assert(load(source, applet, "t", env))()
    function sim:step(dt, fresh)
        self.now = self.now + (dt or 20)
        expire_overrides()
        if fresh ~= false then
            for channel, pos in pairs(self.position) do
                local timestamp = self.now
                self.telem[channel] = {
                    last_update_ms = function () return timestamp end,
                    current = no_data, status_flags = no_data, command_position = no_data,
                    voltage = function () return self.voltages and self.voltages[channel] end,
                    motor_temperature_cdeg = no_data, pcb_temperature_cdeg = no_data,
                    measured_position = function () return pos end,
                }
                if not self.legacy then
                    self.telem[channel].last_position_ms = self.telem[channel].last_update_ms
                end
            end
        end
        local delay
        update, delay = update()
        assert(delay == 20)
    end
    function sim:run(duration, dt, fresh)
        for _ = 1, math.ceil(duration / (dt or 20)) do self:step(dt, fresh) end
    end
    function sim:healthy()
        -- Leave enough VM instructions for the longer cases.
        self:run(2200, 80)
        assert(self.logs[15].state == 1 and self.logs[16].state == 1)
        assert(#self.cuts == 0)
    end
    -- Model a normal pre-arm check unless this case tests script initialization.
    if not options.skip_prearm then
        sim.armed, sim.safety = false, true
        sim:step()
        assert(sim.prearm == true)
        sim.armed, sim.safety = true, false
    end
    return sim
end

local tests = {}

-- Exercise the Phoenix stream and retain slow feedback as a stress case.
-- Separate callbacks keep each case within the Lua instruction budget.
local function feedback_tests(name, check)
    tests[name] = function() check(status_period_ms) end
    tests[name .. "_slow_feedback"] = function() check(200) end
end

function tests.defaults_and_healthy()
    local s = new_sim()
    s:healthy()
    assert(s.messages[1] == "SRVFAIL: Left Tilt servo 15 motor 11")
    assert(s.messages[2] == "SRVFAIL: Right Tilt servo 16 motor 13")
    s:run(10000, 80)
    assert(#s.cuts == 0)
end

function tests.prearm_telemetry()
    local s = new_sim(nil, nil, {skip_prearm = true})
    assert(s.prearm == "SRVFAIL: setup incomplete; see Messages")
    s.armed, s.safety = false, true
    -- The old mapping supplies slots 15/16 rather than the expected 14/15.
    s.position[15], s.position[17] = nil, -57.5
    s:step()
    assert(s.prearm == "SERVO15 slot 14: no fresh position")
    assert(not s.logs[15].connected and s.logs[16].connected)
    s.position[15] = -57.5
    s:step()
    assert(s.prearm == true)
    assert(s.logs[15].connected and s.logs[16].connected)
    s.position[16] = nil
    local last = s.now
    s:step(1000)
    assert(s.prearm == true)
    s:step(1)
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    assert(s.logs[15].connected and not s.logs[16].connected)
    -- A cached angle must stay stale when its timestamp repeats.
    s.now = last
    s:step()
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    s.position[16] = 0/0
    s:step()
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    s.position[16] = -57.5
    s:step()
    assert(s.prearm == true and #s.cuts == 0)
end

function tests.restart_while_armed()
    local s = new_sim(nil, nil, {skip_prearm = true})
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.logs[15].state == 2 and #s.cuts == 0)
    s.armed = false
    s.position[15] = 0/0
    s:step()
    assert(s.prearm == "SERVO15 slot 14: no fresh position")
    -- Arming despite a failed check must keep this instance in report-only mode.
    s.armed = true
    s:run(5000)
    assert(s.logs[15].state == 3 and #s.cuts == 0)
    s.armed = false
    s.position[15] = -57.5
    s:step()
    assert(s.prearm == true)
    s.armed = true
    s:run(5000)
    assert(s.overrides[11])
end

function tests.output_reassignment()
    local s = new_sim()
    s.armed = false
    s.params.SERVO11_FUNCTION = 21 -- rudder
    s:step()
    assert(s.prearm == "SRVFAIL: SERVO11_FUNCTION changed")
    s.params.SERVO11_FUNCTION = 35
    s:step()
    assert(s.prearm == true)
    for _, delay in ipairs({20, 200}) do
        s.armed = true
        s.pwm[15] = 2000
        s:run(5000)
        assert(s.overrides[11])
        s.params.SERVO11_FUNCTION = 21
        local writes = s.writes
        s:run(delay)
        if delay > override_ms then
            assert(next(s.overrides) == nil)
            -- A different writer has taken over the output.
            s.overrides[11], s.pwm[11] = s.now, 1200
        end
        s.params.SERVO11_FUNCTION = 35
        s:step()
        assert(s.overrides[11], "release cancelled an abandoned override")
        s:run(500)
        assert(s.writes == writes and next(s.overrides) == nil)
        s.armed = false
        s:step()
        assert(s.prearm == true)
    end
end

function tests.elevon_vectoring()
    local ok, err = pcall(new_sim, {Q_TILT_FIX_ANGLE = 20, Q_TILT_FIX_GAIN = 1})
    assert(not ok and tostring(err):find("Q_TILT_FIX_GAIN"))
    local s = new_sim({Q_TILT_FIX_ANGLE = 20})
    s:healthy()
    s.pwm[15] = 2000
    s:run(2000)
    s.params.Q_TILT_FIX_GAIN = 1
    s:step()
    s.params.Q_TILT_FIX_GAIN = 0
    s:run(500)
    assert(s.logs[15].state == 2 and #s.cuts == 0)
end

function tests.calibration_snapshot()
    local s = new_sim()
    s.pwm[15], s.position[15] = 1500, 0
    s:healthy()
    s.params.SERVO15_MIN = 1200
    s.params.SERVO15_MAX = 1900
    s:run(3000)
    assert(s.logs[15].expected == 0 and s.logs[15].state == 1 and #s.cuts == 0)
end

function tests.elapsed_time_model()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    for _, dt in ipairs({20, 40, 80, 100, 60}) do
        local before = s.logs[15].expected
        s:step(dt)
        local expected_change = dt * 0.001 * 500 * 115 / 1000
        assert(math.abs(s.logs[15].expected - before - expected_change) < 0.00001)
    end

    -- A healthy servo slewing at 500 us/s must track even with 25 Hz callbacks.
    s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    for i = 1, 125 do
        s.position[15] = -57.5 + math.min(1000, i * 20) * 115 / 1000
        s:step(40)
    end
    assert(s.logs[15].state == 1 and #s.cuts == 0)
    s.pwm[15] = 1000
    s:run(5000)
    assert(s.overrides[11])
end

function tests.reversal_with_sparse_feedback()
    local s = new_sim()
    s:healthy()
    -- The left servo slews at 1500 us/s and reports every 400 ms.
    -- Its first sample misses both targets. The next crossing falls between samples.
    local function travel(pwm, first, target)
        s.pwm[15] = pwm
        for _, pos in ipairs({first, target, target, target}) do
            s.position[15] = nil
            s:run(380)
            s.position[15] = pos
            s:step()
        end
    end
    s.vtol = false
    travel(2000, 11.5, 57.5)
    s.vtol = true
    travel(1000, -11.5, -57.5)
    assert(#s.cuts == 0, "reversal stopped a healthy motor")
end

-- Start in forward flight. Both servos track the same commands, but the
-- left one can have different forward and return speeds (in us/s).
local function check_reversal(forward_rate, return_rate, right_rate, legs, options)
    options = options or {}
    local sample_ms = options.sample_ms or status_period_ms
    local gap_start = options.gap_start_ms or legs[1]
    local gap_end = gap_start + (options.left_gap_ms or 0)
    local demand_step = options.tilt_rate_dps and options.tilt_rate_dps * 0.02 * 1000 / 90 or 1000
    local s = new_sim()
    s.vtol = false
    s.pwm[15], s.pwm[16] = 2000, 2000
    s.position[15], s.position[16] = 57.5, 57.5
    s:healthy()

    local left, right, pwm = 2000, 2000, 2000
    local elapsed = 0
    for i, duration in ipairs(legs) do
        s.vtol = i % 2 == 1
        local target = s.vtol and 1000 or 2000
        local right_step = right_rate * 0.02
        for _ = 1, duration / 20 do
            elapsed = elapsed + 20
            pwm = math.max(pwm - demand_step, math.min(pwm + demand_step, target))
            s.pwm[15], s.pwm[16] = pwm, pwm
            local left_step = (pwm < left and return_rate or forward_rate) * 0.02
            left = math.max(left - left_step, math.min(left + left_step, pwm))
            right = math.max(right - right_step, math.min(right + right_step, pwm))
            local gap = elapsed > gap_start and elapsed < gap_end
            s.position[15] = not gap and (left - 1500) * 0.115 or nil
            s.position[16] = (right - 1500) * 0.115
            s:step(20, elapsed % sample_ms == 0)
        end
    end
    assert(#s.cuts == 0, "reversal stopped a healthy motor")
    for _, message in ipairs(s.messages) do
        assert(not message:find("servo stuck"), "healthy tilt reported stuck during reversal")
    end
end

function tests.reversal_with_same_sign_error()
    -- The left servo stays on one side of the model during the reversal.
    for _, sample_ms in ipairs({20, 100}) do
        check_reversal(1500, 1500, 1800, {800, 400, 4000}, {sample_ms = sample_ms})
    end
end

function tests.travel_from_latest_turn()
    -- Counting travel from the first error misses the last reversal.
    check_reversal(567, 1806, 982, {1200, 1220, 1320, 260, 4000})
end

function tests.ramped_reversal()
    -- The command goes to full forward and back near the saved demand
    -- before the first sample showing the return motion.
    check_reversal(520, 900, 550, {1140, 1460, 4000}, {sample_ms = 100, tilt_rate_dps = 225})
end

function tests.reversal_during_feedback_gap()
    -- Only the left feedback misses the entire forward excursion.
    -- At 2200 us/s even a timer restarted at the end of the first
    -- movement would expire before the model caught up.
    for _, rate in ipairs({1800, 2200}) do
        check_reversal(rate, rate, 1800, {800, 400, 4000}, {left_gap_ms = 800})
    end
end

function tests.shifted_feedback_gap()
    -- Moving the gap changes the measured travel from 126 to 151 us,
    -- either side of the 140 us tolerance.
    for _, start_ms in ipairs({820, 840, 860}) do
        check_reversal(630, 1800, 550, {620, 560, 4000}, {gap_start_ms = start_ms, left_gap_ms = 800})
    end
end

function tests.identical_readings_across_reversal()
    -- The servo reports 1096 us on both sides of the gap, then reaches
    -- 1000 us. The ramped case reports 1128 us on both sides.
    check_reversal(1200, 1800, 550, {620, 560, 4000}, {sample_ms = 100, gap_start_ms = 700, left_gap_ms = 800})
    check_reversal(800, 2200, 550, {540, 780, 4000}, {tilt_rate_dps = 225, gap_start_ms = 700, left_gap_ms = 1000})
end

function tests.turn_on_first_returning_sample()
    -- Only the first sample after the gap agrees with the ramping demand.
    -- It also shows the turn that the next leg must be measured from.
    check_reversal(560, 860, 550, {980, 800, 4000}, {tilt_rate_dps = 225, gap_start_ms = 980, left_gap_ms = 1020})
end

function tests.oscillation_at_fixed_demand()
    local s = new_sim()
    s:healthy()
    s.pwm[15], s.pwm[16], s.position[16] = 2000, 2000, 57.5
    -- Feedback oscillates between 1100 and 1300 us. Each leg exceeds
    -- the travel tolerance, but the command never changed direction.
    for i = 1, 200 do
        local pwm = 1100 + math.abs(i % 50 - 25) * 8
        s.position[15] = (pwm - 1500) * 0.115
        s:step()
    end
    assert(s.overrides[11], "uncommanded oscillation kept restarting the timer")
end

-- Opposite yaw offsets at zero base tilt. Integrate each servo towards the
-- preceding command. Also test slow feedback locked to the yaw cycle.
local function check_periodic_yaw(low, high, period, high_ms, up, down, phase, stagger)
    local s = new_sim()
    local left, right = low, high
    s.pwm[15], s.pwm[16] = left, right
    s.position[15], s.position[16] = (left - 1500) * 0.115, (right - 1500) * 0.115
    s:healthy()
    local function move(pos, target)
        return math.max(pos - down * 0.02, math.min(pos + up * 0.02, target))
    end
    local ambiguous = false
    for t = 0, 3980, 20 do
        local pwm = t % period < high_ms and high or low
        if period == 400 and pwm ~= s.pwm[15] then
            assert(left == s.pwm[15] and right == s.pwm[16], "missed target before reversal")
        end
        s.pwm[15], s.pwm[16] = pwm, low + high - pwm
        s.position[15] = (not phase or (t - phase) % period == 0) and (left - 1500) * 0.115 or nil
        s.position[16] = (not phase or (t - phase - stagger) % period == 0) and (right - 1500) * 0.115 or nil
        s:step()
        ambiguous = ambiguous or s.logs[15].ambiguous
        assert(s.logs[15].state ~= 2 and s.logs[16].state ~= 2 and #s.cuts == 0)
        left, right = move(left, pwm), move(right, s.pwm[16])
    end
    if phase then
        assert(ambiguous and s.logs[15].state == 4 and s.logs[16].state == 1)
    else
        -- The slower tilt can still lag the final reversal at 50 Hz.
        -- It must clear any suspicion as soon as it catches up.
        for _ = 1, 20 do
            s.position[15], s.position[16] = (left - 1500) * 0.115, (right - 1500) * 0.115
            s:step()
            left, right = move(left, s.pwm[15]), move(right, s.pwm[16])
        end
        assert(s.logs[15].state == 1 and s.logs[16].state == 1 and #s.cuts == 0)
    end
end

function tests.periodic_yaw()
    check_periodic_yaw(1035, 1250, 200, 100, 900, 650)
    check_periodic_yaw(1035, 1250, 200, 100, 900, 650, 120, 0)
end

function tests.periodic_yaw_reaching_targets()
    check_periodic_yaw(1014, 1271, 400, 180, 1500, 1500)
    check_periodic_yaw(1014, 1271, 400, 180, 1500, 1500, 200, 100)
end

-- Lua sees just the low command. Between callbacks the servo obeys
-- both halves of the yaw cycle, moving faster towards higher PWM.
feedback_tests("yaw_between_callbacks", function(sample_ms)
    for _, period in ipairs({20, 100}) do
        local s = new_sim()
        local left, right = 1035, 1250
        s.base_tilt = 1000 * 15 / 105
        s.pwm[15], s.pwm[16] = left, right
        s.position[15], s.position[16] = (left - 1500) * 0.115, (right - 1500) * 0.115
        s:healthy()
        local half = period * 0.0005
        for t = period, 5000, period do
            left = math.max(1035, math.min(1250, left + 900 * half) - 650 * half)
            right = math.min(1250, math.max(1035, right - 650 * half) + 900 * half)
            s.position[15], s.position[16] = (left - 1500) * 0.115, (right - 1500) * 0.115
            s:step(period, t % sample_ms == 0)
        end
        assert(#s.cuts == 0 and s.logs[15].state == 4 and s.logs[15].ambiguous)
        assert(s.logs[16].state == 1)
    end
end)

for _, reversed in ipairs({0, 1}) do
    -- A jam at 1500 us is ambiguous while the base is at 1350 us.
    -- Once the base moves past the jam, the whole yaw range is clear.
    tests["yaw_range_and_jam_" .. reversed] = function()
        local s = new_sim({SERVO15_REVERSED = reversed})
        s.base_tilt = 350
        s.pwm[15], s.position[15] = reversed == 0 and 1250 or 1750, 0
        s.pwm[16], s.position[16] = 1450, -5.75
        s:run(5000)
        assert(s.logs[15].ambiguous and #s.cuts == 0)
        s.base_tilt = 900
        s.pwm[15] = reversed == 0 and 1900 or 1100
        s.pwm[16], s.position[16] = 1900, 46
        s:run(4000)
        assert(s.logs[15].state == 2 and s.overrides[11])
    end
end

function tests.yaw_margin_rounding()
    for _, reversed in ipairs({0, 1}) do
        local s = new_sim({SERVO15_REVERSED = reversed})
        s.base_tilt = 1000 * 15 / 105
        s.pwm[15] = reversed == 0 and 1285 or 1714
        s.position[15] = (s.pwm[15] - 1500) * 0.115
        s:healthy()
        -- The other yaw extreme plus the 2% margin is 59.8 degrees.
        -- DroneCAN rounds this outwards to 1.0439453125 radians.
        s.position[15] = math.deg(1.0439453125) * (reversed == 0 and -1 or 1)
        for i = 1, 200 do
            s:step(20, i % 10 == 0)
        end
        assert(s.logs[15].ambiguous and #s.cuts == 0)
    end
end

function tests.forward_jam_above_yaw_limit()
    local s = new_sim()
    s.vtol = false
    s.pwm[15], s.pwm[16] = 2000, 2000
    s.position[15], s.position[16] = 57.5, 57.5
    s:healthy()
    s.assisted = true
    s.position[15] = (1850 - 1500) * 0.115
    s:run(2020)
    assert(s.writes == 0)
    s:step()
    assert(s.overrides[11] == s.now, "inactive yaw masked a forward jam")
end

function tests.yaw_limit_slew_margin()
    -- At 80 degrees a callback can miss a return below Q_TILT_MAX.
    local s = new_sim()
    s.base_tilt = 1000 * 95 / 105
    s.pwm[15], s.pwm[16] = 1905, 1905
    s.position[15], s.position[16] = (1755 - 1500) * 0.115, (1905 - 1500) * 0.115
    s:run(5200)
    assert(s.logs[15].ambiguous and s.writes == 0)
end

function tests.jam_after_ambiguous_demand()
    -- Isolate the effect of the observed demand history without yaw.
    local s = new_sim({Q_TILT_YAW_ANGLE = 0})
    s:healthy()
    -- Jam at 1000 us. Briefly command a return between reports.
    for t = 0, 4000, 20 do
        s.pwm[15] = t % 1000 == 100 and 1130 or 1250
        s:step(20, t % 200 == 0)
    end
    assert(#s.cuts == 0 and s.logs[15].state == 4)
    -- The last ambiguous report was at 3200 ms. Varying demand that
    -- remains entirely above the jam must still confirm after 2 s.
    for t = 4020, 5400, 20 do
        s.pwm[15] = t % 200 < 100 and 1150 or 1250
        s:step(20, t % 200 == 0)
    end
    assert(#s.cuts == 1 and s.overrides[11] == s.now and not s.logs[15].ambiguous)
end

function tests.mismatch_endpoints()
    for _, sign in ipairs({-1, 1}) do
        local s = new_sim({Q_TILT_YAW_ANGLE = 0})
        local demand = 1500 + sign * 500
        local intermediate = 1500 + sign * 200
        s.pwm[15], s.position[15] = demand, sign * 57.5
        s:healthy()
        s.position[15] = 0
        s:run(2000)
        -- The intermediate demand only comes near the new position.
        s.pwm[15] = intermediate
        s:step(20, false)
        s.pwm[15], s.position[15] = demand, sign * 11.5
        s:step()
        assert(s.logs[15].ambiguous and #s.cuts == 0)
        -- Repeat in reverse to check the previous endpoint as well.
        s:run(1980)
        s.pwm[15] = intermediate
        s:step(20, false)
        s.pwm[15], s.position[15] = demand, 0
        s:step()
        assert(s.logs[15].ambiguous and #s.cuts == 0)
        s:run(2020)
        assert(#s.cuts == 1 and s.overrides[11] == s.now)
    end
end

function tests.ambiguous_opposite_side()
    local s = new_sim(nil, nil, {legacy = true})
    s:healthy()
    s.pwm[16] = 2000
    -- The left tilt repeatedly crosses the reported position without
    -- producing a match. It cannot authorise a stop on the right.
    s.position[15] = 0
    for t = 0, 4000, 20 do
        s.pwm[15] = t % 200 < 100 and 1000 or 2000
        s:step(20, t % 200 == 0)
    end
    assert(s.logs[15].state == 4 and s.logs[15].ambiguous)
    assert(s.logs[16].state == 2 and #s.cuts == 0)
    s.position[15] = -57.5
    s:step()
    assert(s.logs[15].state == 1 and s.overrides[13] == s.now)
end

local function check_jam_during_transition(channel, motor, start_pwm, step)
    local s = new_sim(nil, nil, {legacy = channel == 16})
    s.vtol = false
    local other = 31 - channel
    s.pwm[channel], s.position[channel] = start_pwm, 0
    s.pwm[other], s.position[other] = start_pwm, (start_pwm - 1500) * 0.115
    s:run(4500, 100)
    assert(s.logs[channel].state == 2 and #s.cuts == 0)
    s.vtol = true
    for i = 1, 200 do
        s.pwm[channel] = math.max(1000, math.min(2000, start_pwm + step * i))
        s.pwm[other], s.position[other] = s.pwm[channel], (s.pwm[channel] - 1500) * 0.115
        s:step()
        assert(s.overrides[motor] == s.now, "model crossing released a stationary jam")
    end
end

function tests.jam_during_transition_left_forward()
    check_jam_during_transition(15, 11, 2000, -1000)
end

function tests.jam_during_transition_right_backward()
    -- About 750 us/s as on the Phoenix back transition. Both demand and
    -- model pass within tolerance of the jam at the same time.
    check_jam_during_transition(16, 13, 2000, -15)
end

function tests.jam_during_transition_left_backward()
    check_jam_during_transition(15, 11, 1000, 15)
end

function tests.phoenix_transition()
    -- Reduced from log11.bin in #34769. Both tilts followed their commands
    -- during the transition to VTOL, with seconds between Lua callbacks.
    local s = new_sim()
    s.vtol = false
    s.pwm[15], s.pwm[16] = 2000, 2000
    s.position[15], s.position[16] = 57.4, 57.6
    s:healthy()
    s.vtol = true
    for _, sample in ipairs({
        -- Gap (ms), left/right PWM, left/right measured angles (degrees)
        {2972, 1101, 1184, -44.1, -38.4},
        {4710, 1448, 1543,  -6.8,   4.8},
        {6709, 1102, 1183, -43.7, -38.9},
    }) do
        s.pwm[15], s.pwm[16] = sample[2], sample[3]
        s.position[15], s.position[16] = sample[4], sample[5]
        s:step(sample[1])
        assert(s.logs[15].state == 0 and s.logs[16].state == 0)
    end
    s:healthy()
end

function tests.demand_crossing_after_feedback_loss()
    local s = new_sim({Q_TILT_YAW_ANGLE = 0}, nil, {legacy = true})
    s:healthy()
    s.pwm[15] = 1280
    s:run(3000)
    assert(s.overrides[11])

    local function cross_jammed_position()
        s.position[15] = nil
        s:run(1000)
        -- Move the demand for 100 ms while the cached position is stale.
        s.pwm[15] = 1380
        s:run(100)
        -- Only the demand comes within tolerance of the jam on reconnection.
        s.pwm[15], s.position[15] = 1130, -57.5
        s:step()
        assert(s.logs[15].state == 2, "demand crossing cleared a jam after feedback loss")
        -- The model moved from 1280 to 1330 us during the loss, then back to 1320 us.
        assert(math.abs(s.logs[15].expected - (-20.7)) < 0.001)
        s.pwm[15] = 1280
    end

    cross_jammed_position()
    assert(s.overrides[11] == s.now)
    s.pwm[16] = 1280
    s:run(3000)
    assert(s.logs[16].state == 2 and s.overrides[11] == s.now)
    local cuts = #s.cuts
    cross_jammed_position()
    assert(#s.cuts > cuts and s.overrides[11] == s.now and not s.overrides[13])
end

function tests.repeated_and_invalid_feedback()
    local s = new_sim()
    s:healthy()
    s.on_telem_get = function (self, channel)
        if channel ~= 15 then return end
        self.now = self.now + 1
        local timestamp = self.now
        local pos = self.position[channel]
        self.telem[channel] = {
            last_position_ms = function () return timestamp end,
            measured_position = function () return pos end,
        }
        self.on_telem_get = nil
    end
    s:step(20, false)
    assert(s.logs[15].connected and s.logs[15].state == 1,
           "telemetry newer than the callback start was treated as stale")
    s.pwm[15] = 2000
    s:run(3000, 20, false)
    assert(#s.cuts == 0 and s.logs[15].state ~= 2)
    s = new_sim()
    s:healthy()
    s.position[15] = 0/0
    s:run(2200)
    assert(s.logs[15].state == 3 and s.overrides[11])
end

function tests.interrupted_position_error()
    local s = new_sim()
    s:healthy()
    s.position[15] = 57.5
    s:run(1500)
    s.position[15] = -57.5
    s:step()
    s.position[15] = 57.5
    s:run(1900)
    assert(#s.cuts == 0)
    s:run(200)
    assert(s.overrides[11])
end

function tests.startup_loss_and_gap()
    local s = new_sim()
    s.position[15], s.telem[15] = nil, nil
    s:run(1900)
    -- A cached match from before settling cannot authorise the first stop.
    s:run(200, 20, false)
    assert(s.logs[15].state == 3 and s.logs[16].state == 0 and #s.cuts == 0)
    s:step()
    assert(s.overrides[11])
    local function disconnect_warnings()
        local count = 0
        for _, msg in ipairs(s.messages) do
            if msg == "Left Tilt servo disconnected" then count = count + 1 end
        end
        return count
    end
    assert(disconnect_warnings() == 1)
    local cuts = #s.cuts
    s:step(5000)
    s:run(1900)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    s:run(300)
    assert(s.overrides[11] and disconnect_warnings() == 1)
end

function tests.interrupted_suspicion()
    for _, gap in ipairs({false, true}) do
        local s = new_sim()
        s:healthy()
        s.pwm[15] = 2000
        s:run(2100)
        assert(s.logs[15].state == 4)
        if gap then
            s:step(101)
            s:run(2020)
            assert(s.logs[15].state == 0)
        else
            s:run(1020, 20, false)
            assert(s.logs[15].state == 5)
        end
        s:run(2020)
        assert(s.logs[15].state == 4 and #s.cuts == 0)
        s:step()
        assert(s.overrides[11] == s.now)
    end
end

function tests.explicit_channels_and_motor9_mapping()
    local s = new_sim({Q_TILT_MASK = 768, SERVO11_FUNCTION = 82, SERVO13_FUNCTION = 83},
                      {{15, "Left Tilt", 13, -57.5, 57.5}, {16, "Right Tilt", 11, -57.5, 57.5}})
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[13])
end

function tests.independent_calibration()
    local s = new_sim(nil, {{15, "Left Tilt", 11, -45, 65}, {16, "Right Tilt", 13, -57.5, 57.5}})
    s.position[15] = -45
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.logs[15].expected == 65 and s.overrides[11])
    s.position[15] = 65
    s.pwm[16] = 2000
    s:run(5000)
    assert(s.overrides[13])
end

function tests.report_only()
    local s = new_sim(nil, nil, {report_only = true})
    assert(s.messages[1] == "SRVFAIL: Left Tilt servo 15 motor 11")
    assert(s.messages[2] == "SRVFAIL: Right Tilt servo 16 motor 13")
    assert(s.messages[3] == "SRVFAIL: REPORT_ONLY enabled")
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.logs[15].state == 2 and #s.cuts == 0)
    assert(s.messages[#s.messages] == "Left Tilt servo stuck")
    s.position[15], s.position[16] = 57.5, nil
    s:run(4000)
    assert(s.logs[15].state == 1 and s.logs[16].state == 3 and #s.cuts == 0)
    assert(s.messages[#s.messages] == "Right Tilt servo disconnected")
    s.armed = false
    s:step()
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    s.position[16] = -57.5
    s.params.SERVO11_FUNCTION = 21
    s:step()
    assert(s.prearm == "SRVFAIL: SERVO11_FUNCTION changed")
    s.params.SERVO11_FUNCTION = 35
    s:step()
    assert(s.prearm == true)
    s.armed, s.pwm[16] = true, 2000
    s:run(4500)
    assert(s.logs[16].state == 2 and #s.cuts == 0)
end

function tests.phoenix_configuration()
    for _, params in ipairs({
        {Q_TILT_MASK = 3}, {Q_TILT_TYPE = 0}, {Q_TILT_ENABLE = 0},
        {Q_TILT_MASK = 21}, {Q_TILT_MASK = 16, SERVO11_FUNCTION = 37},
        {SERVO15_FUNCTION = 76}, {SERVO11_FUNCTION = 37}, {SERVO11_FUNCTION = 21},
        {SERVO11_FUNCTION = 160}, {SERVO11_FUNCTION = 41}, {SERVO13_FUNCTION = 81},
        {SERVO13_REVERSED = 1}, {SERVO16_MAX = 2200},
        {Q_M_PWM_TYPE = 8}, {Q_M_PWM_MIN = 1100},
    }) do
        assert(not pcall(new_sim, params))
    end
    local right = {16, "Right Tilt", 13, -57.5, 57.5}
    for _, left in ipairs({
        {16, "Left Tilt", 11, -57.5, 57.5},
        {15, "Left Tilt", 13, -57.5, 57.5},
        {15, "Left Tilt", 15, -57.5, 57.5},
        {15, "Left Tilt", 11, 30, 30},
    }) do
        assert(not pcall(new_sim, nil, {left, right}))
    end
end

function tests.motor_mask()
    -- Motor1 and Motor12, on the same physical channels as the Phoenix defaults.
    local s = new_sim({SERVO11_FUNCTION = 33, SERVO13_FUNCTION = 85, Q_TILT_MASK = 2049})
    s:healthy()
    s.pwm[16] = 2000
    s:run(2500)
    assert(s.overrides[13])
    local writes = s.writes
    s.params.Q_TILT_MASK = 20
    s:run(120)
    assert(s.writes == writes and not next(s.overrides))
    s.armed = false
    s:step()
    assert(s.prearm == "SRVFAIL: Q_TILT_MASK changed")
    -- Swapping functions preserves the mask but invalidates the startup pairing.
    s.params.Q_TILT_MASK = 2049
    s.params.SERVO11_FUNCTION, s.params.SERVO13_FUNCTION = 85, 33
    s:step()
    assert(s.prearm:find("FUNCTION changed"))
end

function tests.tilt_tuning()
    local s = new_sim({Q_TILT_RATE_UP = 60, Q_TILT_RATE_DN = 0, Q_TILT_YAW_ANGLE = 10})
    s:healthy()
    s.params.Q_TILT_RATE_UP, s.params.Q_TILT_RATE_DN, s.params.Q_TILT_YAW_ANGLE = 70, 20, 12
    s.pwm[15] = 2000
    s:run(2500)
    assert(s.overrides[11])
end

function tests.remapped_outputs()
    local s = new_sim({
        SERVO7_FUNCTION = 75, SERVO7_MIN = 1000, SERVO7_MAX = 2000, SERVO7_REVERSED = 0,
        SERVO9_FUNCTION = 35, SERVO9_REVERSED = 0,
        SERVO15_FUNCTION = 0, SERVO11_FUNCTION = 0,
    }, {{7, "Left Tilt", 9, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}}, {skip_prearm = true})
    s.armed, s.safety = false, true
    s.pwm[7], s.position[7] = 1000, -57.5
    s:step()
    assert(s.prearm == true)
    s.armed, s.safety = true, false
    s:run(2200)
    assert(s.logs[7].state == 1)
    s.pwm[7], s.base_tilt = 2000, 1000
    s:run(2500)
    assert(s.overrides[9] and not s.overrides[11])
    s.params.SERVO9_FUNCTION = 0
    s:run(120)
    assert(not next(s.overrides))
end

function tests.calibrated_tolerance()
    local s = new_sim({Q_TILT_YAW_ANGLE = 0}, {{15, "Left Tilt", 11, 40, -10}, {16, "Right Tilt", 13, -60, 60}})
    -- A reversed 50 degree span allows 7 degrees, the other side allows 16.8.
    s.position[15], s.position[16] = 33, -44
    s:healthy()
    s.position[15] = 32
    s:run(2100)
    assert(s.overrides[11] and s.logs[16].state == 1)
    s.pwm[15], s.position[15] = 2000, -2
    s:run(2300)
    assert(s.logs[15].expected == -10 and s.overrides[11])
    s.position[15] = -3
    s:run(2200)
    assert(s.logs[15].state == 1 and not next(s.overrides))
end

function tests.prearm_freshness()
    local s = new_sim(nil, nil, {skip_prearm = true})
    s.armed, s.safety = false, true
    s.stall_in_shutdown_pwm = 1500
    s:step()
    assert(s.prearm ~= true, "approved expired positions after a parameter lookup")
    s:step()
    assert(s.prearm == true)
    s.stall_in_log = 101
    s:step()
    assert(s.prearm ~= true, "retained approval after a callback overrun")
    s:step()
    assert(s.prearm == true)
    s.position[16] = nil
    s:run(900, 100)
    s.stall_in_shutdown_pwm = 81
    s:step()
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
end

local function check_stop_freshness(failed, healthy, motor)
    for _, renewing in ipairs({false, true}) do
        for _, delay_ms in ipairs({80, 81}) do
            local s = new_sim()
            s:healthy()
            s.vtol = renewing
            s.pwm[failed] = 2000
            s:run(2600, 80)
            s.position[healthy] = nil
            s:run(900, 100)
            assert((s.overrides[motor] ~= nil) == renewing)
            local writes = s.writes
            s.vtol = true
            s.stall_in_log = delay_ms
            s:step()
            -- Age 1001 ms vetoes the first stop, never a live renewal.
            assert(s.writes == writes + ((renewing or delay_ms == 80) and 1 or 0))
        end
    end
end

function tests.stop_freshness()
    check_stop_freshness(15, 16, 11)
    check_stop_freshness(16, 15, 13)
end

function tests.jam_freshness()
    for _, failed in ipairs({15, 16}) do
        for _, delay in ipairs({0, 1}) do
            local s = new_sim()
            s.vtol = false
            s:healthy()
            s.pwm[failed] = 2000
            s:run(2800, 100)
            assert(s.logs[failed].state == 2 and s.writes == 0)
            s.position[failed] = nil
            s:run(980, 70)
            s.vtol = true
            s.stall_in_log = delay
            s:step()
            -- At 1001 ms the jam report expired during logging. It
            -- cannot start a stop that would then renew during recovery.
            assert(s.writes == (delay == 0 and 1 or 0))
            if delay == 1 then
                s:run(200, 100)
                s.position[failed] = 57.5
                s:run(2300, 100)
                assert(s.writes == 0 and s.logs[failed].state == 1)
            end
        end
    end
end

function tests.mixed_sources_prearm()
    for _, legacy in ipairs({true, false}) do
        local s = new_sim(nil, nil, {legacy = legacy, skip_prearm = true})
        s.armed, s.safety = false, true
        s.voltages = {[15] = 0}
        s:step()
        local expected = legacy and "SERVO15: need position timestamp" or true
        assert(s.prearm == expected)
        s.voltages = nil
        s:step()
        assert(s.prearm == expected)
    end
end

function tests.legacy_sources()
    local s = new_sim(nil, nil, {legacy = true})
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    assert(s.overrides[11])
    s.voltages = {[16] = 0}
    local writes = s.writes
    s:step()
    s.voltages = nil
    s:run(3000)
    assert(s.writes == writes and not next(s.overrides) and s.logs[16].state == 0)
    s.armed = false
    s:step()
    assert(s.prearm == "SERVO16: need position timestamp")
end

function tests.demand_crossing()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(1800)
    s.pwm[15] = 1000
    s:step()
    assert(s.logs[15].state == 1, "fresh demand match should clear suspicion")
    s.pwm[15] = 2000
    s:run(2020)
    assert(#s.cuts == 0)
    s:step()
    assert(s.overrides[11])
end

function tests.recovery()
    local s = new_sim()
    s.now = uint32_t(0) - 6000
    s:healthy()
    s.pwm[16] = 2000
    s:run(2500)
    assert(s.overrides[13])
    s.position[16] = 57.5
    s:run(1800)
    -- Demand leaves tolerance between fresh reports.
    s.pwm[16] = 1000
    s:step(20, false)
    s.pwm[16] = 2000
    s:run(2020)
    s:step(20, false)
    assert(s.overrides[13] == s.now)
    local writes = s.writes
    s:step()
    s:run(120)
    assert(s.writes == writes and not next(s.overrides))
end

function tests.telemetry_loss()
    local s = new_sim()
    s:healthy()
    s.position[15] = nil
    s:run(1000)
    assert(s.logs[15].state == 1)
    s:run(2020)
    assert(s.logs[15].state == 5 and not next(s.overrides))
    s:step()
    assert(s.logs[15].state == 3 and s.overrides[11])
    s.position[15] = -57.5
    s:run(1700)
    s.position[15] = 0/0
    s:step()
    s.position[15] = -57.5
    s:run(2020)
    assert(s.overrides[11] == s.now)
    s:run(140)
    assert(not next(s.overrides))
end

feedback_tests("single_disconnect_yaw_recovery", function(sample_ms)
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1063, 1223
    s.position[15], s.position[16] = -50.255, -31.855
    s:healthy()
    s.position[15] = nil
    s:run(3500, 100)
    assert(s.logs[15].state == 3 and s.overrides[11])

    -- Move at 1200 us/s. The first 50 Hz report after a 160 us reversal
    -- is within tolerance. At 5 Hz the cached angle interrupts recovery.
    local left, right = s.pwm[15], s.pwm[16]
    for t = 0, 3980, 20 do
        if t % 400 == 0 then
            s.pwm[15], s.pwm[16] = s.pwm[16], s.pwm[15]
        end
        left = math.max(left - 24, math.min(left + 24, s.pwm[15]))
        right = math.max(right - 24, math.min(right + 24, s.pwm[16]))
        s.position[15], s.position[16] = (left - 1500) * 0.115, (right - 1500) * 0.115
        s:step(20, (t + 20) % sample_ms == 0)
        if sample_ms == 200 or t <= 2000 then
            assert(s.overrides[11] == s.now)
        end
    end
    if sample_ms == status_period_ms then
        assert(s.logs[15].state == 1 and not next(s.overrides))
    else
        assert(s.logs[15].state == 3 and s.logs[15].evidence == 1)
    end
    for t = 20, 2400, 20 do
        s:step(20, t % sample_ms == 0)
    end
    assert(s.logs[15].state == 1 and not next(s.overrides))
end)

function tests.staggered_disconnect_return()
    for _, returns in ipairs({true, false}) do
        local s = new_sim()
        s:healthy()
        s:run(3020, 20, false)
        -- Only the right stream is back when the left confirms loss.
        s.position[15] = nil
        s:step()
        assert(s.logs[15].state == 3 and s.logs[16].state == 1 and s.writes == 0)
        if returns then
            s.position[15] = -57.5
        end
        s:run(2000, 100)
        assert(s.writes == 0)
        s:step()
        if returns then
            s:run(200, 100)
            assert(s.logs[15].state == 1 and s.writes == 0)
        else
            assert(s.overrides[11] == s.now, "persistent single loss must still stop the motor")
        end
    end
end

local function check_feedback_between_reads(both_missing)
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15] = nil
    s:run(3020, 20, not both_missing)
    assert(s.logs[15].state == 5 and s.logs[16].state == (both_missing and 5 or 1))
    s.position[15] = -41.055
    -- The left report arrives first, then the right, both between reads
    -- on the callback that would otherwise confirm the disconnection.
    s.on_telem_get = function (self, channel)
        if channel ~= 16 then return end
        for ch = 15, 16 do
            self.now = self.now + 1
            local stamp, pos = self.now, self.position[ch]
            self.telem[ch] = {
                last_position_ms = function () return stamp end,
                measured_position = function () return pos end,
            }
        end
        self.on_telem_get = nil
    end
    s:step(20, false)
    for i = 1, 125 do s:step(20, i % 10 == 0) end
    assert(s.writes == 0, "started a stop using inconsistent telemetry")
    assert(s.logs[15].state == 1 and s.logs[16].state == 1)
end

function tests.feedback_between_reads()
    check_feedback_between_reads(true)
end

function tests.single_return_between_reads()
    check_feedback_between_reads(false)
end

local function check_corrected_report(corrected)
    local s = new_sim()
    s.vtol = false
    s:healthy()
    s.pwm[15] = 2000
    s:run(2600, 100)
    assert(s.logs[15].state == 2 and s.writes == 0)
    -- A second report in the same millisecond contradicts either the
    -- jam or the healthy sample that would have authorised the stop.
    local reads = 0
    s.on_telem_get = function (self, channel)
        if channel ~= corrected then return end
        reads = reads + 1
        if reads == 2 then
            self.telem[channel].measured_position = function () return 57.5 end
            self.on_telem_get = nil
        end
    end
    s.vtol = true
    s:step()
    assert(s.writes == 0)
    s:run(180, 20, false)
    assert(s.writes == 0, "reused a superseded sample")
    if corrected == 16 then
        s:step()
        assert(s.overrides[11] == s.now, "new healthy report did not permit the confirmed stop")
    else
        s.position[15] = 57.5
        s:run(2400, 80)
        assert(s.logs[15].state == 1 and s.writes == 0)
    end
end

function tests.changed_opposite_report()
    check_corrected_report(16)
end

function tests.changed_jam_report()
    check_corrected_report(15)
end

function tests.corrected_report_between_callbacks()
    local s = new_sim()
    s.vtol = false
    s:healthy()
    s.pwm[15] = 2000
    s:run(2600, 100)
    assert(s.logs[15].state == 2 and s.writes == 0)
    -- A corrected angle at the jam's timestamp reaches the first
    -- read of the next callback without a distinct observation.
    s.telem[15].measured_position = function () return 57.5 end
    s.vtol = true
    s:step(20, false)
    assert(s.writes == 0, "same-millisecond correction started a stop")
end

local function check_reread_return(fault)
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    if fault == "jam" then
        s.vtol = false
        s.position[15] = 0
        s:run(2400)
        assert(s.logs[15].state == 2)
        s.vtol = true
    else
        s.position[15] = nil
        s:run(3020)
        assert(s.logs[15].state == 5)
    end
    local reads = 0
    s.on_telem_get = function (self, channel)
        if channel ~= 15 then return end
        reads = reads + 1
        if reads ~= 2 then return end
        self.now = self.now + 1
        local stamp = self.now
        self.telem[15] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return -41.055 end,
        }
        self.on_telem_get = nil
    end
    s:step()
    assert(reads == 2 and s.writes == 0)
    -- The matching report was visible only to the final reread. A
    -- single following bad report cannot revive the old stop evidence.
    s.position[15] = fault == "jam" and 0 or 0/0
    s:step()
    assert(s.writes == 0, "stale fault stopped a motor after a matching reread")
    s.position[15] = -41.055
    s:run(1800)
    assert(s.writes == 0, "old fault persisted through matching reports")
end

function tests.reread_return_jam()
    check_reread_return("jam")
end

function tests.reread_return_loss()
    check_reread_return("loss")
end

function tests.reread_opposite_correction()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.vtol = false
    s.position[15] = 0
    s:run(2400)
    assert(s.logs[15].state == 2 and s.writes == 0)
    s.vtol = true
    local reads, stamp = 0, nil
    s.on_telem_get = function (self, channel)
        if channel ~= 16 then return end
        reads = reads + 1
        if reads ~= 2 then return end
        self.now = self.now + 1
        stamp = self.now
        self.telem[16] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return 0 end,
        }
        self.on_telem_get = nil
    end
    s:step()
    assert(reads == 2 and s.writes == 0)
    -- The first report at this timestamp was unhealthy. Its corrected
    -- angle cannot make the other side safe to stop without new evidence.
    s.telem[16].measured_position = function () return -41.055 end
    s:step(20, false)
    assert(s.writes == 0 and not next(s.overrides), "same-time correction authorised a stop")
    s:step()
    assert(s.overrides[11] == s.now, "a distinct healthy report must permit the confirmed jam stop")
end

function tests.corrected_accepted_reread()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.vtol = false
    s.position[15] = 0
    s:run(2600, 100)
    assert(s.logs[15].state == 2 and s.writes == 0)
    s.position[16] = 0
    s:step()
    assert(s.logs[16].state == 4)
    local reads = 0
    s.on_telem_get = function (self, channel)
        if channel ~= 16 then return end
        reads = reads + 1
        if reads ~= 2 then return end
        self.now = self.now + 1
        local stamp = self.now
        self.telem[16] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return 0 end,
        }
        self.on_telem_get = nil
    end
    s.vtol = true
    s:step(20, false)
    assert(reads == 2 and s.writes == 0)
    -- The reread accepted a newer report of the same angle. A later
    -- correction at that timestamp cannot certify the opposite side.
    s.telem[16].measured_position = function () return -41.055 end
    s:step(20, false)
    assert(s.writes == 0, "correction to an accepted reread authorised a stop")
    s.position[16] = -41.055
    s:run(200)
    assert(s.writes > 0, "distinct healthy feedback did not permit the jam stop")
end

function tests.disputed_live_recovery()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15] = 20
    s:run(2600)
    local start = s.overrides[11]
    assert(start == s.now)
    s.position[16] = 10
    s:run(80)
    assert(s.overrides[11] == s.now and s.overrides[11] ~= start)
    s.position[16] = -41.055
    s.position[15] = -41.055
    s:run(2020)
    assert(s.overrides[11] == s.now and s.logs[15].state == 2)
    local reads = 0
    s.on_telem_get = function (self, channel)
        if channel ~= 15 then return end
        reads = reads + 1
        if reads ~= 2 then return end
        local stamp = self.now
        self.telem[15] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return 20 end,
        }
        self.on_telem_get = nil
    end
    local writes = s.writes
    s.stall_in_log = 1
    s:step()
    assert(reads == 2 and s.writes == writes + 1, "contradictory reread released live stop")
    s:run(1800)
    assert(s.overrides[11] == s.now, "disputed sample counted towards recovery")
    s:run(400)
    assert(not next(s.overrides) and s.logs[15].state == 1)
end

function tests.overdue_renewal_quarantine()
    local s = new_sim()
    s:healthy()
    s.position[15] = 30
    s:run(2600)
    assert(s.overrides[11] == s.now)
    local writes = s.writes
    -- Deschedule just before the firmware receives a renewal. The old
    -- timeout expires; the delayed write must be the last stop pulse.
    s.stall_in_write = 30
    s:step(110)
    assert(s.writes == writes + 1 and s.expiries > 0)
    s.position[15] = -57.5
    s:run(1500)
    assert(s.writes == writes + 1 and not next(s.overrides), "delayed write kept renewing")
end

function tests.stale_opposite_after_reversal()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1035, 1250
    s.position[15], s.position[16] = -53.475, -28.75
    s:healthy()
    s.position[15] = nil
    s:run(2640)
    s.pwm[15], s.pwm[16] = 1250, 1035
    s.position[16] = nil
    s:run(380)
    assert(s.logs[15].state == 5 and s.logs[16].state == 1 and s.writes == 0)
    local base = s.now
    local arrival = base + 21
    s.on_telem_get = function (self, channel)
        if channel ~= 16 or (self.now - base):tofloat() < 21 then return end
        self.telem[16] = {
            last_position_ms = function () return arrival end,
            measured_position = function () return -28.75 end,
        }
    end
    -- The right report arrives after the first read but still shows
    -- its old angle. That old HEALTHY state cannot justify a left stop.
    s.stall_in_log = 2
    s:step()
    assert(s.writes == 0, "stale opposite health stopped a motor after reversal")
    s.on_telem_get = nil
    s.position[16] = -53.475
    s:run(2300)
    assert(s.writes > 0, "tracking opposite feedback did not permit a confirmed loss stop")
end

function tests.disputed_last_recovery()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15], s.position[16] = 0, 0
    s:run(2500)
    assert(s.logs[15].state == 2 and s.logs[16].state == 2 and s.writes == 0)
    s.position[16] = -41.055
    s:run(2020)
    assert(s.logs[16].state == 2 and s.logs[16].evidence == 1)
    local reads = 0
    s.on_telem_get = function (self, channel)
        if channel ~= 16 then return end
        reads = reads + 1
        if reads == 2 then
            self.telem[16].measured_position = function () return 0 end
            self.on_telem_get = nil
        end
    end
    s:step()
    assert(reads == 2 and s.logs[16].state == 2 and s.writes == 0)
    assert(s.messages[#s.messages] ~= "Right Tilt servo recovered")
    -- One later matching report cannot clear a disputed recovery and
    -- authorise a stop on the still-failed left side.
    s:step()
    assert(s.logs[16].state == 2 and s.writes == 0)
end

local function check_same_angle_report(fault, period, noise)
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15], s.position[16] = nil, nil
    local base = s.now
    s.on_telem_get = function (self, channel)
        if channel == 15 and fault == "loss" then return end
        local elapsed = (self.now - base):tofloat()
        local phase = channel == 15 and 0 or 1
        if elapsed < phase then return end
        local index = math.floor((elapsed - phase) / period)
        local stamp = base + index * period + phase
        local angle = channel == 15 and 40 or -41.055 + (noise and index % 2 * 0.05 or 0)
        self.telem[channel] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return angle end,
        }
    end
    -- The right servo reports during the 2 ms gap before the final
    -- read at a fixed phase. Matching or tracking newer reports must
    -- not starve a confirmed fault of its first stop.
    for i = 1, 280 do
        s.stall_in_log = 2
        s:step(i == 1 and 20 or 18, false)
    end
    assert(s.logs[15].state == (fault == "loss" and 3 or 2))
    assert(s.logs[16].state == 1)
    assert(s.writes > 0, "unchanged newer reports blocked a confirmed fault")
end

function tests.same_angle_report_jam()
    check_same_angle_report("jam", 20)
end

function tests.noisy_jam_during_recheck()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15] = math.deg(0.5)
    -- The failed tilt alternates between adjacent float16 values at
    -- 50 Hz. Every new report arrives just before the final reread.
    local base = s.now
    s.on_telem_get = function(self, channel)
        if channel ~= 15 then return end
        local index = math.floor(((self.now - base):tofloat() - 1) / 20)
        local stamp = base + index * 20 + 1
        self.telem[15] = {
            last_position_ms = function() return stamp end,
            measured_position = function() return math.deg(0.5 + index % 2 * 2^-11) end,
        }
    end
    for i = 1, 130 do
        s.stall_in_log = 2
        s:step(i == 1 and 20 or 18)
    end
    assert(s.logs[15].state == 2 and s.overrides[11] == s.now)
end

function tests.crossing_during_recheck()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1500, 1500
    s.position[15], s.position[16] = 0, 0
    s:healthy()
    s.position[15] = 40
    s:run(2020)
    -- Equally large errors on opposite sides cannot corroborate a jam.
    local reads = 0
    s.on_telem_get = function(self, channel)
        if channel ~= 15 then return end
        reads = reads + 1
        if reads == 2 then
            local stamp = self.now
            self.telem[15] = {
                last_position_ms = function() return stamp end,
                measured_position = function() return -40 end,
            }
        end
    end
    s.stall_in_log = 1
    s:step()
    assert(reads == 2 and s.writes == 0)
    s.position[15] = -40
    s:run(1800)
    assert(s.writes == 0)
end

function tests.same_angle_report_loss()
    check_same_angle_report("loss", 20)
end

function tests.same_angle_report_slow_loss()
    check_same_angle_report("loss", 200)
end

function tests.tracking_report_during_recheck()
    check_same_angle_report("loss", 100, true)
end

local function check_phase_locked_return(period, noise)
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s:run(3400, 20, false)
    local base = s.now
    s.on_telem_get = function (self, channel)
        local elapsed = (self.now - base):tofloat()
        local phase = channel == 15 and 0 or 1
        if elapsed < period + phase then return end
        local index = math.floor((elapsed - phase) / period)
        local stamp = base + index * period + phase
        local angle = channel == 15 and 0 or -41.055 +
                      (noise and index % 2 * math.deg(2^-11) or 0)
        self.telem[channel] = {
            last_position_ms = function () return stamp end,
            measured_position = function () return angle end,
        }
    end
    -- Every right report first appears on the final read. Recovery
    -- must still accrue fresh reports and permit a confirmed left jam.
    for i = 1, 260 do
        s.stall_in_log = 2
        s:step(i == 1 and 20 or 18, false)
    end
    assert(s.logs[15].state == 2 and s.logs[16].state == 1)
    assert(s.writes > 0, "phase-locked return blocked a confirmed jam")
end

feedback_tests("phase_locked_return_after_dual_loss", function(sample_ms)
    check_phase_locked_return(sample_ms, false)
end)

feedback_tests("phase_locked_noisy_return", function(sample_ms)
    check_phase_locked_return(sample_ms, true)
end)

for _, lagging in ipairs({15, 16}) do
    -- Stagger the returning streams by one callback at 50 Hz or half
    -- a report period at 5 Hz. Reverse yaw as the second side recovers.
    feedback_tests("dual_disconnect_yaw_recovery_" .. lagging, function(sample_ms)
        local offset = math.max(20, sample_ms / 2)
        local second_start = math.max(40, sample_ms)
        local reversal = second_start + 2000 + sample_ms
        local other = 31 - lagging
        local s = new_sim()
        s.base_tilt = 1000 * 15 / 105
        s.pwm[lagging], s.pwm[other] = 1035, 1250
        s.position[lagging], s.position[other] = -53.475, -28.75
        s:healthy()
        s:run(3200, 20, false)
        assert(s.logs[15].state == 3 and s.logs[16].state == 3)
        local a, b = 1035, 1250
        for t = 20, 5400, 20 do
            a = math.min(a + 18, s.pwm[lagging])
            b = math.max(b - 18, s.pwm[other])
            if t == reversal then
                s.pwm[lagging], s.pwm[other] = 1250, 1035
            end
            s.position[lagging] = t >= second_start and t % sample_ms == 0 and (a - 1500) * 0.115 or nil
            s.position[other] = (t - offset) % sample_ms == 0 and (b - 1500) * 0.115 or nil
            s:step()
        end
        assert(s.writes == 0, "yaw started a new stop after both streams returned")
        assert(s.logs[15].state == 1 and s.logs[16].state == 1)
    end)
end

function tests.jam_after_dual_disconnect()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(3200, 20, false)
    s.position[15] = nil
    s:run(1800)
    -- The first position from the left shows a jam. The right recovers
    -- while the new left-side evidence is still being confirmed.
    s.position[15] = -57.5
    s:run(2020)
    assert(s.logs[15].state == 3 and s.logs[15].evidence == 4)
    assert(s.logs[16].state == 1 and s.writes == 0)
    s:step()
    assert(s.logs[15].state == 2 and s.overrides[11] == s.now)
end

function tests.interrupted_recovery_then_loss()
    local s = new_sim()
    s:healthy()
    s:run(3200, 20, false)
    s:run(1800)
    s.position[16] = nil
    s:run(3020)
    assert(s.logs[16].state == 3 and s.logs[16].evidence == 5)
    assert(s.logs[15].state == 1 and s.writes == 0)
    s:step()
    assert(s.logs[16].evidence == 3 and s.overrides[13] == s.now)
end

function tests.ambiguous_jam_after_expiry()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 2000, 2000
    s.position[15], s.position[16] = -53.475, 57.5
    s:run(4600)
    assert(s.overrides[11])
    local writes = s.writes
    s:step(150)
    -- The same 1035 us position is consistent with unseen yaw after
    -- the gap. Keep the fault latched without restarting the stop.
    s.pwm[15], s.pwm[16], s.position[16] = 1250, 1035, -53.475
    s:run(4000)
    assert(s.logs[15].state == 2 and s.logs[15].ambiguous and s.writes == writes)
    -- When the entire range moves clear the stationary jam must stop the motor again.
    s.pwm[15], s.pwm[16], s.position[16] = 2000, 2000, 57.5
    s:run(2000)
    assert(s.writes == writes)
    s:run(100)
    assert(s.overrides[11] == s.now)
end

function tests.expired_stop_after_rollover()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    local last = assert(s.overrides[11])
    s.armed = false
    s:run(300)
    assert(not next(s.overrides))
    -- Rearm just before the old write timestamp repeats one millis() cycle later.
    s.now = last - 4060
    s:step()
    s.armed, s.vtol = true, false
    s:run(4060)
    assert(s.logs[15].state == 2 and not next(s.overrides))
    s.vtol = true
    s.position[15] = 57.5
    s:step()
    assert(not next(s.overrides), "renewed a stop from a previous millis() cycle")
end

function tests.other_side()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    assert(s.overrides[11])
    s.position[16] = 57.5
    s:run(120)
    assert(s.overrides[11] == s.now)
    s:run(2500)
    assert(s.logs[16].state == 2 and s.overrides[11] == s.now and not s.overrides[13])
    s.position[15] = 57.5
    s:run(2020)
    assert(s.overrides[11] == s.now and not s.overrides[13])
    s:run(220)
    assert(s.logs[15].state == 1 and not next(s.overrides))
    -- Elapsed time alone cannot prove that the output loop has released.
    s.pwm[11] = 1000
    s:run(500)
    assert(not next(s.overrides))
    s.pwm[11] = 1100
    s:step()
    assert(s.overrides[13] == s.now and not s.overrides[11])
end

for _, first in ipairs({15, 16}) do
    tests["second_stream_lost_" .. first] = function()
        local s = new_sim()
        local second = 31 - first
        local motor, other_motor = first == 15 and 11 or 13, first == 15 and 13 or 11
        s:healthy()
        s.position[first] = nil
        s:run(3200)
        assert(s.overrides[motor] == s.now)
        s.position[second] = nil
        s:run(3500)
        assert(s.logs[second].state == 3 and s.overrides[motor] == s.now and s.expiries == 0)
        -- A single good report does not permit transfer.
        s.position[first] = -57.5
        s:step()
        s.position[first] = nil
        s:run(1200)
        assert(s.overrides[motor] == s.now and s.expiries == 0)
        s.position[first] = -57.5
        s:run(2020)
        assert(s.overrides[motor] == s.now)
        s:run(300)
        assert(not s.overrides[motor] and s.overrides[other_motor] == s.now)
    end
end

function tests.resume_live_stop_during_crossing()
    local s = new_sim()
    s.pwm[15], s.position[15] = 2000, 0
    s.pwm[16], s.position[16] = 2000, 57.5
    s:run(4600)
    assert(s.overrides[11] == s.now)
    for t = 20, 1200, 20 do
        local pwm = 2000 - t * 0.75
        s.pwm[15], s.pwm[16] = pwm, pwm
        -- An opposite-side outlier cannot release a stop during a crossing.
        local outlier = t == 520
        s.position[16] = (pwm - 1500) * 0.115 - (outlier and 20 or 0)
        local writes = s.writes
        s:step()
        assert(s.logs[15].state == 2 and s.overrides[11])
        assert(s.writes == writes + 1)
    end
end

function tests.live_stop_during_recovery()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    s.position[15], s.position[16] = 57.5, 57.5
    s:run(100)
    s.position[16] = -57.5
    s:step()
    assert(s.overrides[11] == s.now)
    s:run(2100)
    assert(s.logs[15].state == 1 and not next(s.overrides))
end

function tests.renewal_margin()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2200)
    s:step(101)
    assert(s.logs[15].state == 0 and #s.cuts == 0)
    s:run(4200)
    for _, dt in ipairs({101, 110, 119}) do
        assert(s.overrides[11] == s.now)
        s:step(dt)
        assert(s.overrides[11] == s.now and s.expiries == 0)
        s:step()
    end
    local writes = s.writes
    s.stall_in_log = 1
    s:step(119)
    s:step(1) -- let the simulated output loop expire the override
    assert(s.writes == writes and not next(s.overrides))
end

for _, delay in ipairs({"start", "log", "lookup", "combined"}) do
    tests["timing_" .. delay] = function()
        local s = new_sim()
        s:healthy()
        s.pwm[15] = 2000
        s:run(2400)
        s:step(100)
        assert(s.overrides[11] == s.now)
        local writes = s.writes
        if delay == "log" then s.stall_in_log = 101 end
        if delay == "lookup" then s.stall_in_shutdown_pwm = 5000 end
        if delay == "combined" then s.stall_in_log = 60 end
        s:step(delay == "start" and 120 or 60)
        s:run(1900)
        assert(s.writes == writes and not next(s.overrides))
        s:run(300)
        assert(s.overrides[11] == s.now, "forgot a confirmed failure")
    end
end

function tests.missed_renewal_during_confirmation()
    local s = new_sim()
    s:healthy()
    s.position[15] = 0
    s:run(2400, 60)
    s.position[15] = nil
    s:run(3000, 60)
    assert(s.logs[15].state == 2 and s.logs[15].evidence == 5 and s.overrides[11] == s.now)
    local writes, messages = s.writes, #s.messages
    -- The pending disconnect would confirm, but 60 ms between starts
    -- plus 60 ms in logging misses the 120 ms renewal deadline.
    s.stall_in_log = 60
    s:step(60)
    assert(s.writes == writes and #s.messages == messages)
    assert(s.logs[15].state == 2 and s.logs[15].evidence == 0)
end

function tests.recovered_during_gap()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    assert(s.overrides[11])
    local writes = s.writes
    s.position[15] = 57.5
    s:step(5000)
    -- At 5 Hz the first fresh sample can trail the restart of settling.
    for i = 1, 125 do
        s:step(20, i % 10 == 0)
        assert(s.writes == writes, "stopped a recovered servo after a gap")
    end
    assert(s.logs[15].state == 1)
end

function tests.overrun_during_confirmation()
    local s = new_sim()
    s:healthy()
    s.position[15] = nil
    s:run(3020)
    assert(s.logs[15].state == 5)
    -- A stall inside the next update must discard the pending loss, just
    -- like a stall before entry. It must not latch or announce a failure.
    s.on_telem_get = function (self)
        self.now = self.now + 5000
        self.on_telem_get = nil
    end
    s:step(20, false)
    assert(s.logs[15].state == 0)
    s.position[15] = -57.5
    s:step()
    s:healthy()
    for _, msg in ipairs(s.messages) do
        assert(not msg:find("servo disconnected"))
    end
end

function tests.report_only_overrun()
    local s = new_sim(nil, nil, {report_only = true})
    s:healthy()
    s.pwm[15] = 2000
    s:run(2020)
    assert(s.logs[15].state == 4)
    s.stall_in_shutdown_pwm = 101
    s:step()
    assert(s.logs[15].state == 0, "logged a discarded diagnosis during commissioning")
end

function tests.overrun_during_recovery()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 2000, 2000
    s.position[15], s.position[16] = 0, 57.5
    s:run(4600)
    assert(s.overrides[11])
    -- Hold demand at the jam for exactly 2 s from the first match. A
    -- delayed update must not commit the apparent recovery or announce it.
    s.pwm[15], s.pwm[16], s.position[16] = 1500, 1500, 0
    s:run(2020)
    s.stall_in_log = 5000
    s:step()
    assert(s.logs[15].state == 2, "logged a discarded recovery")
    s.pwm[15], s.pwm[16], s.position[16] = 1143, 1143, -41.055
    s:run(2100)
    assert(s.logs[15].state == 2 and s.overrides[11] == s.now)
    for _, msg in ipairs(s.messages) do
        assert(not msg:find("servo recovered"))
    end
end

function tests.cached_match_after_gap()
    local s = new_sim()
    s.pwm[15], s.pwm[16] = 1143, 1143
    s.position[15], s.position[16] = -41.055, -41.055
    s:healthy()
    s.position[15] = nil
    s:run(3100)
    assert(s.overrides[11])
    local writes = s.writes
    s:step(5000, false)
    s.position[15] = -41.055
    for i = 1, 110 do
        s:step(20, i % 10 == 0)
    end
    -- The recovery clock trails settling by one report. A yaw step
    -- interrupts agreement before the next fresh position arrives.
    s.pwm[15], s.pwm[16] = 1285, 1000
    s:run(180, 20, false)
    assert(s.writes == writes)
    s.position[15], s.position[16] = -24.725, -57.5
    s:run(2100)
    assert(s.writes == writes and s.logs[15].state == 1)
end

function tests.invalid_pwm()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(2500)
    assert(s.overrides[11])
    s.pwm[15] = 0
    s:run(3000)
    assert(s.overrides[11] == s.now, "lost command cleared a confirmed failure")
    s.pwm[15] = 2000
    s:run(2000)
    assert(s.overrides[11] == s.now)
    s:run(100)
    assert(s.overrides[11])
end

function tests.mode_and_arming()
    local s = new_sim()
    s.safety = true
    s.vtol, s.assisted = false, true
    -- Keep the jam at 1000 us outside the yaw range throughout the mode changes.
    s.pwm[15], s.pwm[16], s.position[16] = 1400, 1400, -11.5
    s:run(4200)
    assert(s.logs[15].state == 2 and #s.cuts == 0)
    s.vtol = true
    s:step()
    assert(s.overrides[11])
    s.vtol = false
    s:run(120)
    assert(not next(s.overrides))
    s.assisted = false
    s:step()
    s.assisted = true
    s:run(200)
    assert(not next(s.overrides), "mode entry mistaken for completed forward transition")
    s.assisted = false
    s.pwm[15], s.pwm[16], s.position[16] = 2000, 2000, 57.5
    s:step()
    s.assisted = true
    s:step()
    assert(not next(s.overrides), "one forward sample enabled assisted shutdown")
    s.assisted = false
    s:step()
    s:step()
    s.assisted = true
    s:step()
    assert(s.overrides[11])
    s.armed = false
    s:run(120)
    assert(s.logs[15].state == 0 and not next(s.overrides))
end

function tests.assistance_ends_during_dual_fault()
    local s = new_sim()
    s.vtol = false
    s.pwm[15], s.pwm[16], s.position[16] = 2000, 2000, 57.5
    s:run(4200)
    s.assisted = true
    s:step()
    assert(s.overrides[11])
    s.position[16] = nil
    s:run(3200)
    assert(s.logs[16].state == 3 and s.overrides[11] == s.now)
    s.assisted = false
    s:run(120)
    assert(not next(s.overrides))
    local writes = s.writes
    s.assisted = true
    s:run(500)
    assert(s.logs[15].state == 2 and s.logs[16].state == 3 and s.writes == writes)
    s.position[16] = 57.5
    s:run(2100)
    assert(s.overrides[11] == s.now)
end

function tests.flap_forward_threshold()
    -- Plane publishes 1000 times the tilt fraction in single precision.
    for flap, scaled in pairs({[10] = 888.888916015625, [15] = 833.33331298828125}) do
        local s = new_sim({Q_TILT_WING_FLAP = flap, Q_TILT_YAW_ANGLE = 0})
        s.vtol = false
        s.base_tilt = scaled - 0.01
        s.pwm[15] = 2000
        s:run(4200)
        s.assisted = true
        s:step()
        assert(s.logs[15].state == 2 and #s.cuts == 0)
        s.assisted = false
        s.base_tilt = scaled
        s:step()
        s.assisted = true
        s:step()
        assert(not next(s.overrides), "VTOL tilt can already meet the flap threshold")
        s.assisted = false
        s:step()
        s:step()
        s.assisted = true
        s:step()
        assert(s.overrides[11])
    end
end

-- Simulate the rate-limited Phoenix tilt commands.
feedback_tests("reversal_fast", function(sample_ms)
    check_reversal(650, 900, 550, {900, 900, 4000}, {tilt_rate_dps = 80, sample_ms = sample_ms})
end)

feedback_tests("reversal_slow", function(sample_ms)
    check_reversal(520, 900, 550, {940, 1320, 4000}, {tilt_rate_dps = 90, sample_ms = sample_ms})
end)

feedback_tests("reversal_forward", function(sample_ms)
    check_reversal(520, 900, 550, {940, 1320, 4000}, {tilt_rate_dps = 16, sample_ms = sample_ms})
end)

feedback_tests("reversal_repeated", function(sample_ms)
    check_reversal(1000, 1000, 550, {760, 360, 440, 420, 4000}, {tilt_rate_dps = 80, sample_ms = sample_ms})
end)

local names = {}
for name in pairs(tests) do
    names[#names + 1] = name
end
table.sort(names)

local index = 0
local function run_next()
    index = index + 1
    local name = names[index]
    if name == nil then
        gcs:send_text(6, string.format("Passed %u ServoFailDetect regression tests", #names))
        return
    end
    gcs:send_text(6, "SFD test: " .. name)
    tests[name]()
    return run_next, 100
end

return run_next, 100
