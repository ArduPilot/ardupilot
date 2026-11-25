-- Run in ArduPilot Lua via QuadPlane.ServoFailDetectRegression.
-- Simulated inputs make scheduling and fault cases deterministic; timestamps
-- use the firmware's uint32_t binding, including across millis() rollover.

local applet = "scripts/modules/ServoFailDetect.lua"
local file = assert(io.open(applet, "r"))
local applet_source = file:read("a")
file:close()
local override_ms = 120
local function no_data() return nil end

local function new_sim(parameters, config, skip_prearm, verify_legacy_source)
    local sim = {
        now = uint32_t(0), armed = true, safety = false, vtol = true, assisted = false,
        params = {
            Q_M_PWM_MIN = 1000, Q_TILT_MASK = 20,
            SERVO15_FUNCTION = 75, SERVO16_FUNCTION = 76,
            SERVO11_FUNCTION = 35, SERVO13_FUNCTION = 37,
            SERVO15_MIN = 1000, SERVO15_MAX = 2000,
            SERVO16_MIN = 1000, SERVO16_MAX = 2000,
        },
        pwm = {[11] = 1100, [13] = 1100, [15] = 1000, [16] = 1000},
        position = {[15] = -57.5, [16] = -57.5},
        telem = {}, overrides = {}, expiries = 0, cuts = {}, logs = {}, messages = {},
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
            sim.logs[values[3] + 1] = {expected = values[4], connected = values[5], state = values[6]}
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
        get_safety_state = function () return sim.safety end,
        get_output_pwm_chan = function (_, channel)
            expire_overrides()
            return sim.pwm[channel + 1]
        end,
        set_output_pwm_chan_timeout = function (_, channel, pwm, timeout)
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
                sim.overrides[channel] = sim.now
                sim.cuts[#sim.cuts + 1] = {channel = channel, time = sim.now}
            end
        end,
    }

    local source = applet_source
    if verify_legacy_source then
        local changes
        source, changes = source:gsub("local LEGACY_POSITION_ONLY = false", "local LEGACY_POSITION_ONLY = true")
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
        self:run(2200)
        assert(self.logs[15].state == 1 and self.logs[16].state == 1)
        assert(#self.cuts == 0)
    end
    -- Model a normal pre-arm check unless this case tests script initialization.
    if not skip_prearm then
        sim.armed, sim.safety = false, true
        sim:step()
        assert(sim.prearm == true)
        sim.armed, sim.safety = true, false
    end
    return sim
end

local tests = {}

function tests.defaults_and_healthy()
    local s = new_sim()
    s:healthy()
    assert(s.messages[1] == "SRVFAIL: Left Tilt servo 15 motor 11")
    assert(s.messages[2] == "SRVFAIL: Right Tilt servo 16 motor 13")
    s:run(10000, 80)
    assert(#s.cuts == 0)
end

function tests.legacy_position_only_telemetry()
    local unverified = new_sim(nil, nil, true)
    unverified.legacy, unverified.armed = true, false
    unverified:step()
    assert(unverified.prearm == "SRVFAIL: verify legacy position source")
    unverified.armed = true
    unverified.pwm[15] = 2000
    unverified:run(5000)
    assert(unverified.logs[15].state == 2 and #unverified.cuts == 0)

    local monitor = new_sim(nil, {{15, "Left Tilt", nil, -57.5, 57.5}, {16, "Right Tilt", nil, -57.5, 57.5}}, true)
    monitor.legacy, monitor.armed = true, false
    monitor:step()
    assert(monitor.prearm == true)

    local s = new_sim(nil, nil, true, true)
    s.legacy = true
    s.armed = false
    s:step()
    assert(s.prearm == true)
    s.armed = true
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    s.voltages = {[16] = 24}
    s:step()
    assert(next(s.overrides) == nil)
    s.voltages = {[15] = 0}
    s:run(5000)
    assert(next(s.overrides) == nil)
    s.armed = false
    s:step()
    assert(s.prearm == "SERVO15: need position timestamp")
end

function tests.prearm_telemetry()
    local s = new_sim(nil, nil, true)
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
    s:step(1000)
    assert(s.prearm == true)
    s:step(1)
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    assert(s.logs[15].connected and not s.logs[16].connected)
    s.position[16] = 0/0
    s:step()
    assert(s.prearm == "SERVO16 slot 15: no fresh position")
    s.position[16] = -57.5
    s:step()
    assert(s.prearm == true and #s.cuts == 0)
end

function tests.restart_while_armed()
    local s = new_sim(nil, nil, true)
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
    s.armed = true
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    s.params.SERVO11_FUNCTION = 21
    local cuts = #s.cuts
    s:step()
    assert(s.overrides[11], "zero-timeout release wrote to the reassigned output")
    s:run(200)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    s.params.SERVO11_FUNCTION = 35
    s:run(500)
    assert(#s.cuts == cuts)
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

function tests.individual_failures()
    for _, side in ipairs({{15, 11}, {16, 13}}) do
        local s = new_sim()
        s:healthy()
        s.pwm[side[1]] = 2000
        s:run(5000)
        assert(#s.cuts > 0 and s.overrides[side[2]])
        for _, cut in ipairs(s.cuts) do assert(cut.channel == side[2]) end
        s.position[side[1]] = 57.5
        s:step()
        assert(next(s.overrides) == nil)
    end
end

function tests.both_failed_and_pending_error()
    local s = new_sim()
    s:healthy()
    s.pwm[15], s.pwm[16] = 2000, 2000
    s:run(5000)
    assert(s.logs[15].state == 2 and s.logs[16].state == 2 and #s.cuts == 0)
    s.position[16] = 57.5
    s:step()
    assert(s.overrides[11])
    -- A pending fault on the other side already releases the existing cut.
    s.position[16] = -57.5
    s:step()
    assert(next(s.overrides) == nil)
    s:run(2200)
    local cuts = #s.cuts
    s:run(1000)
    assert(#s.cuts == cuts)
    s.position[15] = 57.5
    s:run(100)
    assert(s.overrides[13])
end

function tests.scheduling_gap_restarts_detection()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    local expiries = s.expiries
    for _, gap in ipairs({40, 60, 80, 100}) do
        s:step(gap)
        assert(s.overrides[11] and s.pwm[11] == 1000)
        assert(s.expiries == expiries, "motor shutdown expired during an accepted callback gap")
    end
    local cuts = #s.cuts
    s:step(5000)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    assert(s.pwm[11] == 1100, "release reapplied shutdown PWM after expiry")
    s:run(3900)
    assert(#s.cuts == cuts)
    s:run(400)
    assert(#s.cuts > cuts)
    -- Exercise healthy servos moving during repeated 1--8 second stalls.
    s = new_sim()
    s:healthy()
    for _, gap in ipairs({1000, 8000, 5000, 2000, 5000}) do
        s.pwm[15], s.pwm[16] = 2000, 2000
        s.position[15], s.position[16] = 57.5, 57.5
        s:step(gap)
    end
    s:run(5000)
    assert(#s.cuts == 0)
end

function tests.stall_inside_callback()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    local cuts = #s.cuts
    s.stall_in_log = 5000
    s:step()
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    assert(s.pwm[11] == 1100, "release reapplied shutdown PWM after expiry")
    s:run(3900)
    assert(#s.cuts == cuts)
end

function tests.override_renewal_deadline()
    -- The time since the last renewal matters even when neither the callback
    -- interval nor the time spent in this callback exceeds MAX_GAP_MS alone.
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    local cuts = #s.cuts
    local expiries = s.expiries
    s.stall_in_log = 70
    s:step(60)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    assert(s.expiries == expiries + 1 and s.pwm[11] == 1100,
           "expired shutdown was renewed after a combined scheduling delay")

    -- A delayed shutdown PWM read can also let an override expire.
    s:run(5000)
    assert(s.overrides[11])
    cuts = #s.cuts
    s.stall_in_shutdown_pwm = 2000
    s:step()
    assert(#s.cuts == cuts and next(s.overrides) == nil and s.pwm[11] == 1100)
    -- Timely updates between repeated stalls must not revive the old failure.
    for _ = 1, 5 do
        s:step(101)
        s:run(500)
    end
    assert(#s.cuts == cuts)
    s:run(5000)
    assert(s.overrides[11])
end

function tests.telemetry_loss_and_recovery()
    local s = new_sim()
    s:healthy()
    s.position[15] = nil
    s:run(2900)
    assert(#s.cuts == 0)
    s:run(300)
    assert(s.logs[15].state == 3 and s.overrides[11])
    s.position[15] = -57.5
    s:step()
    assert(next(s.overrides) == nil and s.logs[15].state == 1)
    s:run(2200)
    assert(s.logs[15].state == 1)
    s.position[15], s.position[16] = nil, nil
    local cuts = #s.cuts
    s:run(5000)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
end

function tests.confirmed_fault_during_feedback_loss()
    local function check_failed_servo_loss(position)
        local s = new_sim()
        s:healthy()
        s.pwm[15] = 2000
        s:run(5000)
        assert(s.overrides[11])
        s.position[15] = position
        s:step()
        assert(s.overrides[11] and s.logs[15].state == 2)
        s.position[15] = -57.5
        s:step()
        assert(s.overrides[11] and s.logs[15].state == 2,
               "telemetry recovery released a confirmed servo failure")
        s.position[15] = position
        s:run(4000)
        assert(s.overrides[11] and s.logs[15].state == 3)
        s.position[15] = -57.5
        s:step()
        assert(s.overrides[11] and s.logs[15].state == 3,
               "telemetry recovery released a disconnected servo")
        s.position[15] = 57.5
        s:step()
        assert(next(s.overrides) == nil and s.logs[15].state == 1)
    end
    check_failed_servo_loss(nil)
    check_failed_servo_loss(0/0)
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
    assert(#s.cuts == 0)
    s:run(300)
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

function tests.invalid_pwm_restarts_detection()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    s.pwm[15] = 0
    s:step()
    assert(next(s.overrides) == nil)
    local cuts = #s.cuts
    s.pwm[15] = 2000
    s:run(3900)
    assert(#s.cuts == cuts)
    s:run(400)
    assert(s.overrides[11])
end

function tests.safety_and_arming()
    local s = new_sim()
    s.armed, s.safety = false, true
    s:run(2200)
    assert(s.logs[15].state == 0 and s.prearm == true)
    s.safety = false
    s:healthy()
    s.armed = true
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    s.safety = true
    s:run(200)
    assert(s.overrides[11], "safety state interrupted shutdown while armed")
    local cuts = #s.cuts
    s.armed = false
    s:run(100)
    assert(#s.cuts == cuts and next(s.overrides) == nil)
    -- Switchless boards continue to report true after arming.
    s.armed = true
    s:run(3900)
    assert(#s.cuts == cuts)
    s:run(400)
    assert(s.overrides[11])
end

function tests.flight_modes()
    local s = new_sim()
    s.vtol, s.assisted = false, true
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(#s.cuts == 0) -- unknown transition history at startup
    s.vtol = true
    s:step()
    assert(s.overrides[11])
    local cuts = #s.cuts
    s.vtol = false
    s:run(100)
    assert(#s.cuts == cuts and next(s.overrides) == nil) -- forward transition
    s.assisted = false
    s:run(100)
    s.assisted = true
    s:step()
    assert(s.overrides[11]) -- assisted flight after completed transition
    cuts = #s.cuts
    s:step(5000)
    s:run(5000)
    assert(#s.cuts == cuts) -- history invalidated by the gap
end

function tests.reversed_calibration_and_rollover()
    local s = new_sim(nil, {{15, "Left Tilt", 11, 57.5, -57.5}, {16, "Right Tilt", 13, 57.5, -57.5}})
    s.now = uint32_t(0) - 1000
    s.position[15], s.position[16] = 57.5, 57.5
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    s.position[15] = -57.5
    s:step()
    assert(next(s.overrides) == nil)
end

function tests.explicit_channels_and_motor9_mapping()
    local s = new_sim({Q_TILT_MASK = 768, SERVO11_FUNCTION = 82, SERVO13_FUNCTION = 83},
                      {{15, "Left Tilt", 13, -57.5, 57.5}, {16, "Right Tilt", 11, -57.5, 57.5}})
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[13])
end

function tests.monitor_only_and_independent_calibration()
    local s = new_sim(nil, {{15, "Left Tilt", nil, -45, 65}, {16, "Right Tilt", 13, -57.5, 57.5}})
    s.position[15] = -45
    s:healthy()
    assert(s.messages[1] == "SRVFAIL: Left Tilt servo 15 motor none")
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.logs[15].state == 2 and #s.cuts == 0)
    s.position[15] = 65
    s.pwm[16] = 2000
    s:run(5000)
    assert(s.overrides[13])
    s = new_sim(nil, {{15, "Left Tilt", nil, -57.5, 57.5}, {16, "Right Tilt", nil, -57.5, 57.5}})
    s:healthy()
    s.position[15] = nil
    s:run(5000)
    assert(s.logs[15].state == 3 and #s.cuts == 0)
end

function tests.invalid_configuration()
    new_sim({SERVO15_FUNCTION = 41, SERVO16_FUNCTION = 41})
    new_sim({SERVO15_FUNCTION = 45, SERVO16_FUNCTION = 45})
    new_sim({SERVO15_FUNCTION = 46, SERVO16_FUNCTION = 47})
    for _, params in ipairs({
        {Q_TILT_MASK = 0}, {Q_TILT_MASK = 1}, {Q_TILT_MASK = 7},
        {SERVO15_FUNCTION = 4}, {SERVO15_FUNCTION = 76}, {SERVO16_FUNCTION = 75},
        {SERVO15_MAX = 1000}, {SERVO11_FUNCTION = 33},
    }) do
        local ok, err = pcall(function () new_sim(params) end)
        assert(not ok and tostring(err):find("SRVFAIL:"), "invalid configuration was accepted")
    end
    for _, config in ipairs({
        {{0, "Left Tilt", 11, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 0, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{-1, "Left Tilt", 11, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 11.5, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 33, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{16, "Left Tilt", 11, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 13, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 15, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 11, 57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
        {{15, "Left Tilt", 11, -57.5, 57.5}},
    }) do
        local ok, err = pcall(function () new_sim(nil, config) end)
        assert(not ok and tostring(err):find("SRVFAIL:"), "expected servo configuration error, got " .. tostring(err))
    end
end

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
