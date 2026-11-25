-- Run in ArduPilot Lua via QuadPlane.ServoFailDetectRegression.
-- Simulated inputs make scheduling and fault cases deterministic; timestamps
-- use the firmware's uint32_t binding, including across millis() rollover.

local applet = "scripts/modules/ServoFailDetect.lua"
local file = assert(io.open(applet, "r"))
local applet_source = file:read("a")
file:close()
local override_ms = 120
local function no_data() return nil end

local function new_sim(parameters, config, options)
    options = options or {}
    local sim = {
        now = uint32_t(0), armed = true, safety = false, vtol = true, assisted = false,
        legacy = options.legacy,
        params = {
            Q_M_PWM_MIN = 1000, Q_TILT_MASK = 20,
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
            assert(not options.report_only, "report-only mode wrote a motor output")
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
                sim.overrides[channel] = sim.now
                sim.cuts[#sim.cuts + 1] = {channel = channel, time = sim.now}
            end
        end,
    }

    local source = applet_source
    if options.report_only ~= nil then
        local changes
        source, changes = source:gsub("local REPORT_ONLY = false", "local REPORT_ONLY = " .. tostring(options.report_only))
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
    if not options.skip_prearm then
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
    -- Plane 4.7 has last_update_ms only. Use the supplied applet unchanged.
    local s = new_sim(nil, nil, {legacy = true})
    s.armed = false
    s:step(1001, false)
    assert(s.prearm == "SERVO15 slot 14: no fresh position")
    s:step()
    assert(s.prearm == true)
    s.armed = true
    s:healthy()
    s.pwm[15] = 2000
    s:run(5000)
    assert(s.overrides[11])
    -- A shared clock is ambiguous once a non-position source updates the slot.
    s.voltages = {[16] = 24}
    s:step()
    assert(next(s.overrides) == nil)
    s.voltages = {[15] = 0}
    s:run(5000)
    assert(next(s.overrides) == nil)
    s.armed = false
    s:step()
    assert(s.prearm == "SERVO15: need position timestamp")

    local monitor = new_sim(nil, nil, {legacy = true, report_only = true})
    monitor:healthy()
    monitor.position[16] = nil
    monitor:run(4000)
    assert(monitor.logs[16].state == 3 and #monitor.cuts == 0)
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

function tests.demand_ahead_of_model()
    local s = new_sim()
    s.pwm[15], s.position[15] = 2000, 57.5
    s:healthy()

    -- Briefly commanding the jammed angle must not reset a pending or confirmed fault.
    s.pwm[16] = 2000
    s:run(1500)
    s.pwm[16] = 1000
    s:step()
    s.pwm[16] = 2000
    s:run(1000)
    assert(s.overrides[13], "demand crossing restarted the stuck timer")
    s.pwm[16] = 1000
    s:step()
    assert(s.overrides[13] == s.now, "demand crossing cleared a confirmed fault")
    s.pwm[16] = 2000

    -- As in the Phoenix back transition, the other tilt tracks the demand
    -- at about 1000 us/s while the model advances at 500 us/s.
    for i = 1, 30 do
        s.pwm[15] = 2000 - 20 * i
        s.position[15] = 57.5 - 2.3 * i + 2
        s:step()
        assert(s.overrides[13] == s.now, "fast tracking interrupted the opposite shutdown")
    end
    assert(math.abs(s.logs[15].expected - 23) < 0.001)
    s.position[15] = -11.5
    for _ = 1, 30 do
        s:step()
        assert(s.overrides[13] == s.now, "shutdown interrupted while model caught up")
    end

    -- With 115 degrees of travel the demand tolerance is 16.1 degrees.
    s.pwm[15], s.position[15] = 2000, 41.5
    s:step()
    assert(s.overrides[13] == s.now, "16 degree demand error blocked renewal")
    local last_cut = s.overrides[13]
    s.position[15] = 41.3
    s:step()
    assert(s.overrides[13] == last_cut, "16.2 degree demand error allowed renewal")
    -- One bad sample blocks renewal until the model catches up, even
    -- when the next sample matches the demand.
    s.position[15] = 57.5
    s:run(override_ms)
    assert(s.expiries == 1 and next(s.overrides) == nil)
    s:run(800)
    assert(s.overrides[13] == s.now and s.logs[15].state == 1)

    -- On a step, even normal 1000 us/s travel takes the servo outside
    -- both tolerances. The opposite shutdown lapses until the model catches up.
    s:run(300)
    s.pwm[15] = 1000
    for i = 1, 50 do
        s.position[15] = 57.5 - 2.3 * i
        s:step()
    end
    assert(s.expiries == 2 and next(s.overrides) == nil)
    s:run(700)
    assert(next(s.overrides) == nil and s.logs[16].state == 2)
    s:run(60)
    assert(s.overrides[13] == s.now and s.logs[15].state == 1)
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
    local sample_ms = options.sample_ms or 20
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

function tests.reversal_before_reaching_demand()
    -- The left servo tracks all three legs faster than the 500 us/s model.
    -- Neither of the first two legs lasts long enough to reach demand.
    check_reversal(650, 900, 550, {900, 900, 4000})
    -- At just over model speed, progress on the forward leg matters too.
    check_reversal(520, 900, 550, {940, 1320, 4000})
end

function tests.successive_reversals()
    -- The second forward leg ends short of the first turning point.
    -- Measure progress from the latest turn, not the furthest excursion.
    check_reversal(1000, 1000, 550, {760, 360, 440, 420, 4000})
    -- The first forward leg covers only 130 us, within the 14% tolerance.
    check_reversal(650, 1500, 550, {680, 200, 900, 900, 4000})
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

local function check_jam_during_gap(position, repeat_ms)
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    s:run(1000)
    -- The command returns to the jammed angle during an 800 ms gap.
    -- The first fresh reading agrees with it, but the servo never moved.
    s.position[15] = nil
    s:run(400)
    s.pwm[15] = 1000
    s:run(380)
    s.position[15] = position
    s:step()
    -- Reading the same sample again must not confirm agreement.
    s:run(repeat_ms, 20, false)
    s.pwm[15] = 2000
    s:run(500 - repeat_ms)
    assert(#s.cuts == 0, "jam confirmed too early")
    s:step()
    assert(s.overrides[11], "gap and command crossing hid a stationary jam")
end

function tests.stationary_jam_during_feedback_gap()
    check_jam_during_gap(-57.5, 0)
end

function tests.jitter_during_feedback_gap()
    -- A 0.1 degree change on the first returning sample is enough to
    -- look like motion even though the tilt is still jammed.
    check_jam_during_gap(-57.4, 0)
    check_jam_during_gap(-57.4, 80)
end

function tests.oscillation_at_fixed_demand()
    local s = new_sim()
    s:healthy()
    s.pwm[15] = 2000
    -- Feedback oscillates between 1100 and 1300 us. Each leg exceeds
    -- the travel tolerance, but the command never changed direction.
    for i = 1, 200 do
        local pwm = 1100 + math.abs(i % 50 - 25) * 8
        s.position[15] = (pwm - 1500) * 0.115
        s:step()
    end
    assert(s.overrides[11], "uncommanded oscillation kept restarting the timer")
end

function tests.jam_after_partial_travel()
    local s = new_sim()
    s:healthy()
    -- The left servo moves ahead of the model but jams halfway.
    -- Passing demand through the jam must not buy another two seconds.
    s.pwm[15] = 2000
    for i = 1, 20 do
        s.position[15] = -57.5 + i * 57.5 / 20
        s:step()
    end
    s.pwm[15] = 1000
    s:run(1200)
    s.pwm[15] = 1500
    s:step()
    s.pwm[15] = 1000
    s:run(600)
    assert(s.overrides[11], "demand passing a stationary jam restarted the timer")
end

function tests.jam_during_transition()
    local function cross(channel, motor, start_pwm, step)
        local s = new_sim(nil, nil, {legacy = channel == 16})
        s.vtol = false
        s.pwm[channel], s.position[channel] = start_pwm, 0
        s:run(4500)
        assert(s.logs[channel].state == 2 and #s.cuts == 0)
        s.vtol = true
        for i = 1, 200 do
            s.pwm[channel] = math.max(1000, math.min(2000, start_pwm + step * i))
            s:step()
            assert(s.overrides[motor] == s.now, "model crossing released a stationary jam")
        end
    end
    cross(15, 11, 2000, -1000)
    -- About 750 us/s as on the Phoenix back transition. Both demand and
    -- model pass within tolerance of the jam at the same time.
    cross(16, 13, 2000, -15)
    cross(15, 11, 1000, 15)
end

function tests.jam_recovery()
    local s = new_sim()
    s.pwm[15], s.position[15] = 2000, 0
    s:run(4500)
    assert(s.overrides[11])
    s.pwm[15] = 1600
    s:run(900)
    -- Both positions agree with the model. Only the second is more
    -- than 16.1 degrees from the confirmed jam.
    s.position[15] = 16
    s:step()
    assert(s.overrides[11])
    s.position[15] = 16.2
    s:step()
    assert(next(s.overrides) == nil)

    -- A new jam at a different angle must survive disconnection and
    -- reconnection while the model passes through it.
    s.position[15], s.pwm[15] = 34.5, 1000
    s:run(3000)
    assert(s.overrides[11])
    s.position[15] = nil
    s:run(4000)
    assert(s.logs[15].state == 3)
    s.pwm[15] = 2000
    s:run(1600)
    s.position[15] = 34.5
    s:step()
    assert(s.overrides[11])
    -- Disagreement after the crossing is interrupted by another period
    -- of agreement. It must take a full two seconds to reclassify the fault.
    s:run(900)
    s.pwm[15] = 1800
    s:run(1500)
    s.position[15] = 15
    s:step()
    assert(s.logs[15].state == 3, "counted time in tolerance towards a stuck fault")
    s:run(2100)
    assert(s.logs[15].state == 2)
    s.position[15] = 34.5
    s:step()
    assert(s.overrides[11], "reclassification replaced the original jam angle")
    s.pwm[15] = 2000
    s.position[15] = 57.5
    s:run(400)
    assert(next(s.overrides) == nil)
end

function tests.jam_recovery_timer()
    local s = new_sim()
    s.now = uint32_t(0) - 8500
    s:healthy()
    s.pwm[15] = 2000
    s:run(2000)
    -- The servo reaches a new target just before confirmation, while
    -- the model is still catching up. It need not move again to recover.
    s.pwm[15] = 1500
    for i = 1, 15 do
        s.position[15] = -57.5 + 57.5 * i / 15
        s:step()
    end
    s:run(2360)
    assert(s.overrides[11])
    -- Demand changes just before recovery, with the model still in range.
    s.pwm[15] = 1000
    s:run(120)
    assert(s.overrides[11])
    s.pwm[15] = 1500
    s:run(1000)
    s.position[15] = 0/0
    s:step()
    s.position[15] = 0
    s:step()
    -- 10 Hz feedback across millis() rollover. Repeated samples cannot
    -- finish recovery even once two seconds have elapsed.
    s:run(2000, 100)
    s:run(80, 20, false)
    assert(s.overrides[11] == s.now)
    s:step()
    assert(next(s.overrides) == nil and s.logs[15].state == 1)
end

function tests.jam_recovery_between_samples()
    local s = new_sim()
    s.pwm[15] = 1300
    s:run(4500)
    assert(s.overrides[11])
    s.pwm[15] = 1000
    s:run(1800)
    -- Demand leaves the jam angle during an 800 ms feedback gap.
    s.pwm[15] = 1300
    s:run(200, 20, false)
    s.pwm[15] = 1000
    s:run(580, 20, false)
    s:step()
    assert(s.overrides[11] == s.now, "recovery ignored demand between samples")
    s:run(2000)
    assert(s.overrides[11] == s.now)
    s:step()
    assert(next(s.overrides) == nil and s.logs[15].state == 1)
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
    -- One outlier must neither release nor renew the existing shutdown.
    -- At 10 Hz the next sample can arrive exactly at the override deadline.
    for _, recovery_ms in ipairs({40, 100, 120, 140}) do
        local last_cut = s.overrides[11]
        local expiries = s.expiries
        s.position[16] = -57.5
        s:step()
        assert(s.overrides[11] == last_cut)
        s:run(recovery_ms - 40, 20, false)
        s.position[16] = 57.5
        s:step()
        if recovery_ms < override_ms then
            assert(s.expiries == expiries)
        else
            assert(s.expiries == expiries + 1 and next(s.overrides) == nil)
            -- The release guard runs for another override period after expiry.
            s:run(2 * override_ms - recovery_ms)
            assert(s.logs[15].state == 2, "lost jam at expiry")
            assert(next(s.overrides) == nil, "restarted shutdown too soon")
            s:step()
        end
        assert(s.overrides[11] == s.now)
    end
    -- A sustained error must let the override expire and block new cuts.
    local expiries = s.expiries
    s.position[16] = -57.5
    s:run(override_ms)
    assert(next(s.overrides) == nil and s.expiries == expiries + 1)
    local cuts = #s.cuts
    s:run(3200)
    assert(#s.cuts == cuts)
    s.position[15] = 57.5
    s:run(100)
    assert(s.overrides[13])
end

function tests.isolated_late_renewal()
    local s = new_sim()
    s:healthy()
    s.position[16] = 57.5
    s:run(2000)
    s:step(101)
    assert(#s.cuts == 0 and s.logs[16].state == 0, "late callback confirmed a new fault")
    s:run(4200)
    assert(s.overrides[13])
    for _, gap in ipairs({101, 110, 119}) do
        s:step()
        s:step(gap)
        assert(s.overrides[13] == s.now and s.expiries == 0, "isolated delay restarted the motor")
    end
    s:step(101)
    assert(next(s.overrides) == nil and s.logs[16].state == 0, "repeated delays renewed the override")
    s:run(4200)
    assert(s.overrides[13])
    s:step(override_ms)
    assert(next(s.overrides) == nil and s.logs[16].state == 0, "renewed an expired override")
    s:run(4200)
    assert(s.overrides[13])
    s.stall_in_shutdown_pwm = 10
    s:step(110)
    assert(next(s.overrides) == nil and s.pwm[13] == 1100, "missed deadline during PWM lookup")
    s:run(4200)
    assert(s.overrides[13])
    s.position[16] = 0/0
    s:step(110)
    assert(next(s.overrides) == nil, "late renewal with invalid feedback")
    s.position[16] = 57.5
    s:run(500)
    assert(next(s.overrides) == nil, "late callback retained an ineligible failure")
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

    -- Same delay, but a new pending error means no renewal is attempted.
    s:run(5000)
    s.position[16] = 57.5
    s.stall_in_log = 70
    s:step(60)
    assert(next(s.overrides) == nil)
    s.position[16] = -57.5
    s:run(override_ms)
    assert(s.logs[15].state == 2 and next(s.overrides) == nil)
    s:step()
    assert(s.overrides[11] == s.now)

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

    -- Withholding renewal must not mask a real scheduling delay.
    s.position[16] = 57.5
    s:step()
    s.position[16] = -57.5
    s:step(101)
    s:step()
    assert(next(s.overrides) == nil and s.logs[15].state == 0, "missed deadline after a scheduling delay")
end

function tests.telemetry_loss_and_recovery()
    local s = new_sim()
    s:healthy()
    s.position[15] = nil
    s:run(2900)
    assert(#s.cuts == 0)
    s:run(300)
    assert(s.logs[15].state == 3 and s.overrides[11])

    -- A brief loss on the healthy side blocks shutdown until it settles again.
    s.position[16] = nil
    s:run(1100)
    assert(next(s.overrides) == nil)
    local cuts = #s.cuts
    s.position[16] = -57.5
    s:run(2000)
    assert(s.logs[16].state == 0 and #s.cuts == cuts)
    s:run(40)
    assert(s.logs[16].state == 1 and s.overrides[11])

    s.position[15] = -57.5
    s:step()
    assert(next(s.overrides) == nil and s.logs[15].state == 1)
    s:run(2200)
    assert(s.logs[15].state == 1)
    s.position[15], s.position[16] = nil, nil
    cuts = #s.cuts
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

function tests.demand_crossing_after_feedback_loss()
    local s = new_sim(nil, nil, {legacy = true})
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
    assert(s.logs[16].state == 2 and next(s.overrides) == nil)
    local cuts = #s.cuts
    cross_jammed_position()
    assert(#s.cuts == cuts, "two jammed servos must inhibit both shutdowns")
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
    s.position[15] = nil
    s:run(3400)
    assert(s.logs[15].state == 0 and #s.cuts == cuts, "feedback loss overrode invalid tilt PWM")
    s.position[15] = -57.5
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

function tests.invalid_configuration()
    new_sim({SERVO15_FUNCTION = 41, SERVO16_FUNCTION = 41})
    new_sim({SERVO15_FUNCTION = 45, SERVO16_FUNCTION = 45})
    new_sim({SERVO15_FUNCTION = 46, SERVO16_FUNCTION = 47})
    assert(not pcall(new_sim, nil, nil, {report_only = 0}), "invalid REPORT_ONLY setting accepted")
    assert(not pcall(new_sim, {SERVO11_FUNCTION = 33}, nil, {report_only = true}), "unchecked report-only motor")
    for _, params in ipairs({
        {Q_TILT_MASK = 0}, {Q_TILT_MASK = 1}, {Q_TILT_MASK = 7},
        {SERVO15_FUNCTION = 4}, {SERVO15_FUNCTION = 76}, {SERVO16_FUNCTION = 75},
        {SERVO15_MAX = 1000}, {SERVO11_FUNCTION = 33},
    }) do
        local ok, err = pcall(function () new_sim(params) end)
        assert(not ok and tostring(err):find("SRVFAIL:"), "invalid configuration was accepted")
    end
    for _, config in ipairs({
        {{15, "Left Tilt", nil, -57.5, 57.5}, {16, "Right Tilt", 13, -57.5, 57.5}},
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
