-- Report stuck or disconnected QuadPlane tilt servos.
-- Check feedback against both PWM demand and a slew-limited model before
-- timing a new position error. A confirmed jam needs measured movement
-- or sustained agreement to recover as the model passes the jammed angle.
-- Stopping a configured motor requires a confirmed failure on its side
-- and a healthy servo on the other side.

-- Motor shutdown is enabled by default. Set REPORT_ONLY to true for
-- commissioning and test flights with the same servo and motor assignments.
local REPORT_ONLY = false

-- Phoenix configuration, left then right. Verify both pairs for your aircraft.
-- Both channels are 1-based SERVO outputs (1 to 32). For Motor3 on SERVO11, enter 11.
-- Angles are measured feedback in degrees at SERVOx_MIN and SERVOx_MAX, respectively.
-- Calibrate each servo separately. SERVOx_REVERSED does not swap these raw PWM endpoints.
-- Reload on the ground after editing. See ServoFailDetect.md for setup and testing.
local servo_config = {
    -- Servo   Name          Motor   Angle at MIN   Angle at MAX
    {  15,     "Left Tilt",    11,        -57.5,          57.5 },
    {  16,     "Right Tilt",   13,        -57.5,          57.5 },
}

-- Maximum age of a valid position sample, including for the pre-arm check.
local TIMEOUT_MS = uint32_t(1000)

-- Maximum model slew in microseconds of PWM per second.
local EXPECTED_SLEW_RATE_US_PER_SECOND = 500

-- Allowable error as a percentage of the calibrated range
local ERROR_PERCENT = 14

-- A position error or loss of valid feedback must persist longer than this to confirm a fault.
local ERROR_MS = uint32_t(2000)

local PERIOD_MS = 20
local MAX_GAP_MS = 100
-- Allow one extra update period (20 ms) beyond the normal 100 ms limit
-- to renew an existing shutdown before the motor output resumes.
local OVERRIDE_MS = MAX_GAP_MS + PERIOD_MS

local MAV_SEVERITY = {
    EMERGENCY = 0,
    ALERT = 1,
    CRITICAL = 2,
    ERROR = 3,
    WARNING = 4,
    NOTICE = 5,
    INFO = 6,
    DEBUG = 7
}

-- helper function to constrain value between min and max
local function constrain(val, min_lim, max_lim)
    val = math.min(val, max_lim)
    val = math.max(val, min_lim)
    return val
end

local function finite(value)
    return value ~= nil and value == value and math.abs(value) < math.huge
end

-- SRV supports Motor1 to Motor32. This applet accepts only the logical
-- motors documented for Q_TILT_MASK (Motor1 to Motor12), numbered from 1 here.
local function motor_function(motor)
    if motor <= 8 then
        return 32 + motor
    end
    return 73 + motor -- Motor9 through Motor12
end

---create a servo object to manage a single servo
---@param channel integer -- channel number of the servo (1 to 32)
---@param name string -- name to report as
---@param motorChannel integer -- motor output channel (1 to 32)
---@param min_angle number -- measured angle in degrees at SERVOx_MIN
---@param max_angle number -- measured angle in degrees at SERVOx_MAX
---@return table -- servo object
local function servo(channel, name, motorChannel, min_angle, max_angle)
    assert((channel >= 1) and (channel <= 32), "Invalid servo channel")
    assert((motorChannel >= 1) and (motorChannel <= 32), "Invalid motor channel")

    local state = {
        inactive = 0,
        active = 1,
        stuck = 2,
        disconnected = 3,
    }

    local self = {
        offset = 0,
        scale = 0,
        connected = nil, -- no valid feedback or disconnect warning yet
        state = state.inactive,
        activation_ms = nil,
        pwm = nil,
        pos = nil,
        stuck_ms = nil,
        jam_pos = nil,
        recovery_ms = nil,
        max_error = nil,
        loss_ms = nil,
        last_telem_ms = nil,
    }

    -- Keep both PWM endpoints and the resulting scale fixed until the script is reloaded.
    local prefix = "SERVO" .. channel .. "_"
    local pwm_min = param:get(prefix .. "MIN")
    local pwm_max = param:get(prefix .. "MAX")
    assert(pwm_min ~= nil and pwm_max ~= nil and pwm_max > pwm_min, "SRVFAIL: invalid servo PWM range")

    local missing_position = string.format("SERVO%u slot %u: no fresh position", channel, channel - 1)
    local mixed_updates = string.format("SERVO%u: need position timestamp", channel)
    channel = channel - 1

    local range_angle = max_angle - min_angle
    local range_pwm = pwm_max - pwm_min
    self.scale = range_angle / range_pwm
    self.offset = min_angle
    self.max_error = math.abs(range_angle) * ERROR_PERCENT * 0.01
    self.settle_ms = (range_pwm / EXPECTED_SLEW_RATE_US_PER_SECOND) * 1000

    local function reset_feedback()
        self.pos = nil
        self.stuck_ms = nil
        self.pending_error = false
        self.recovery_ms = nil
        self.last_telem_ms = nil
    end

    self.reset = function ()
        reset_feedback()
        self.jam_pos = nil
        self.pwm = nil
        self.state = state.inactive
        self.activation_ms = nil
        self.loss_ms = nil
    end

    self.disconnected = function (now_ms)

        local failed = (self.state == state.stuck) or (self.state == state.disconnected)
        reset_feedback()
        self.loss_ms = self.loss_ms or now_ms
        if not failed then
            self.state = state.inactive
        end
        if ((now_ms - self.loss_ms) > ERROR_MS) and
           (failed or ((now_ms - self.activation_ms):tofloat() >= self.settle_ms)) then
            self.state = state.disconnected
        end
        if self.connected or (self.connected == nil and self.state == state.disconnected) then
            gcs:send_text(MAV_SEVERITY.ERROR, name .. " servo disconnected")
            self.connected = false
        end
    end

    --- Update servo
    ---@param active boolean -- true if the servo is expected to be moving
    ---@param dt_ms number -- milliseconds since the previous update
    self.update = function (active, dt_ms)

        -- The pre-arm check needs feedback even with the safety switch engaged.
        local telem = servo_telem:get_telem(channel)
        -- Read the clock after the sample so its unsigned age cannot underflow.
        local now_ms = millis()
        local last_ms
        self.feedback_error = missing_position
        if telem then
            if telem.last_position_ms then
                last_ms = telem:last_position_ms()
            elseif telem:voltage() or telem:current() or telem:status_flags() or telem:command_position() or
                   telem:motor_temperature_cdeg() or telem:pcb_temperature_cdeg() then
                -- A shared timestamp can advance without a position update.
                -- Reject a slot if it contains fields outside actuator Status.
                self.feedback_valid = false
                self.feedback_error = mixed_updates
                if not self.mixed_updates then
                    gcs:send_text(MAV_SEVERITY.WARNING, mixed_updates)
                    self.mixed_updates = true
                end
                self.reset()
                return
            else
                -- Plane 4.7 has only a shared timestamp. Standard DroneCAN
                -- actuator Status always includes the measured position.
                last_ms = telem:last_update_ms()
            end
        end
        local pos = telem and telem:measured_position()
        self.feedback_valid = finite(pos) and (now_ms - last_ms) <= TIMEOUT_MS

        -- Update active state
        if active == false then
            -- Not expecting servo to move
            self.reset()
            return
        end

        if (self.state == state.inactive) and (self.activation_ms == nil) then
            -- Just become active
            self.activation_ms = now_ms
        end

        -- Get the PWM for the channel
        local pwm = SRV_Channels:get_output_pwm_chan(channel)

        if (pwm == nil) or (pwm <= 0) then
            -- Without a valid command the position model cannot track the servo.
            self.reset()
            return
        end

        -- Keep slewing through feedback loss. Seeding from demand on
        -- reconnection could clear a confirmed jam as the command passes it.
        if self.pwm == nil then
            self.pwm = pwm
        else
            local max_change = EXPECTED_SLEW_RATE_US_PER_SECOND * dt_ms * 0.001
            self.pwm = constrain(pwm, self.pwm - max_change, self.pwm + max_change)
        end

        if not self.feedback_valid then
            self.disconnected(now_ms)
            return
        end

        -- Restart settling on reconnection only if no failure was confirmed.
        if not self.connected and
           (self.state ~= state.stuck) and (self.state ~= state.disconnected) then
            self.activation_ms = now_ms
            self.state = state.inactive
            self.pwm = pwm
        end
        self.connected = true
        self.loss_ms = nil

        --- Not expecting servo to be in the correct position if inactive
        if self.state == state.inactive then
            -- Give servo some time to get to initial position after activation
            if self.activation_ms ~= nil then
                if (now_ms - self.activation_ms):tofloat() < self.settle_ms then
                    return
                end
                self.activation_ms = nil
                self.state = state.active
            end
            self.pos = nil
            return
        end

        -- Keep the logged model angle independent of the demand check below.
        self.pos = ((self.pwm - pwm_min) * self.scale) + self.offset
        local demand = ((pwm - pwm_min) * self.scale) + self.offset

        -- A ramp can go out and back between reported turns, even while
        -- the position timestamp is unchanged.
        if self.stuck_ms and math.abs(demand - self.motion_demand) > self.max_error then
            self.demand_changed = true
        end

        -- Model or demand leaving the last sample between samples restarts recovery.
        if self.recovery_ms ~= nil then
            if math.abs(self.pos - pos) > self.max_error or
               math.abs(demand - pos) > self.max_error then
                self.recovery_ms = nil
            end
        end

        -- Only a new sample can confirm a failure or recovery.
        local previous_ms = self.last_telem_ms
        if last_ms == previous_ms then
            return
        end
        self.last_telem_ms = last_ms

        -- Check error
        local err = pos - self.pos
        local stuck = math.abs(err) > self.max_error
        local at_demand = math.abs(pos - demand) <= self.max_error

        if stuck == false then
            self.stuck_ms = nil
            self.pending_error = false
            -- The model and demand can both pass through a stationary jam.
            -- Require sustained agreement if the servo is still within
            -- tolerance of the angle where the jam was confirmed.
            if self.jam_pos ~= nil and math.abs(pos - self.jam_pos) <= self.max_error then
                if not at_demand then
                    self.recovery_ms = nil
                    return
                end
                self.recovery_ms = self.recovery_ms or now_ms
                if (now_ms - self.recovery_ms) <= ERROR_MS then
                    return
                end
            end
            self.jam_pos = nil
            self.recovery_ms = nil
            self.state = state.active
            return
        end
        self.recovery_ms = nil

        -- Error and already in correct state
        if self.state == state.stuck then
            return
        end

        -- A fast servo can track the demand ahead of the slew model.
        if self.stuck_ms == nil and self.state == state.active and at_demand then
            return
        end

        -- Start the timer or restart it if the servo crossed the model.
        local previous_pos = self.last_pos
        self.last_pos = pos
        if self.stuck_ms == nil or (err > 0) ~= self.stuck_high then
            self.pending_error = true
            self.stuck_ms = now_ms
            self.stuck_high = err > 0
            self.gap_at_demand = false
            self.motion_start = pos
            self.motion_demand = demand
            self.demand_changed = false
            self.motion_start_ms = now_ms
            return
        end

        -- Record a measured turn before waiting for another sample. The
        -- first position after a gap may be the only evidence of the turn.
        local demand_changed = self.demand_changed
        local movement = pos - previous_pos
        if movement * (previous_pos - self.motion_start) < 0 then
            self.motion_start = previous_pos
            -- Oscillation short of a fixed demand must not buy more time.
            if demand_changed then
                self.motion_demand = demand
                self.demand_changed = false
                self.motion_start_ms = now_ms
            end
        end

        -- A feedback gap long enough for the model to travel one tolerance
        -- can hide a turn even if both readings are identical. Wait for a
        -- second fresh match so a single crossing cannot erase a pending jam.
        if self.state == state.active and at_demand then
            if self.gap_at_demand then
                self.stuck_ms = nil
                return
            end
            if demand_changed and (last_ms - previous_ms):tofloat() > self.settle_ms * ERROR_PERCENT * 0.01 then
                self.gap_at_demand = true
                return
            end
        end
        self.gap_at_demand = false

        if self.state == state.active and math.abs(pos - self.motion_start) > self.max_error then
            if at_demand and movement * err > 0 then
                -- Keep blocking the opposite shutdown until the model agrees.
                self.stuck_ms = nil
                return
            end
            if movement * (demand - pos) > 0 then
                -- Count from the last turn with a significant demand change,
                -- or from the first error if there was no such turn.
                self.stuck_ms = self.motion_start_ms
            end
        end

        -- Check if stuck timeout has elapsed
        if (now_ms - self.stuck_ms) > ERROR_MS then
            -- Keep the original jam angle through loss and return of feedback.
            self.jam_pos = self.jam_pos or pos
            self.state = state.stuck
            gcs:send_text(MAV_SEVERITY.ERROR, name .. " servo stuck")
        end

    end

    -- Return the zero-based motor output to stop, or nil and true to let its timeout run.
    self.check_failsafe = function (other, current_motor, late)

        local failed = (self.state == state.stuck) or (self.state == state.disconnected)
        if not failed then
            return
        end

        local motor = motorChannel - 1
        local continuing = motor == current_motor and self.state == state.stuck
        if late and (not continuing or not self.feedback_valid) then
            return
        end

        if not other.connected or other.state ~= state.active or other.last_telem_ms == nil then
            return
        end
        if other.pending_error then
            -- A possible second fault blocks new stops and renewals. Only an
            -- existing shutdown for a stuck servo can run to its deadline.
            return nil, continuing
        end
        return motor

    end

    -- Keep SCHK.channel zero-based to match CSRV.Id and the flown script.
    self.log = function ()
        local pos = 0/0 -- nan
        if self.pos ~= nil then
            pos = self.pos
        end

        logger:write("SCHK",
                     "channel,expectedPos,connected,state",
                     "BfBB",
                     "#d--",
                     "----",
                     channel,
                     pos,
                     self.feedback_valid,
                     self.state)
    end

    return self
end

local mapping = {}
local function mapping_value(name)
    local value = param:get(name)
    if value ~= nil then
        mapping[#mapping + 1] = {param = Parameter(name), expected = value, error = "SRVFAIL: " .. name .. " changed"}
    end
    return value
end

local function check_mapping()
    for _, entry in ipairs(mapping) do
        if entry.param:get() ~= entry.expected then
            return entry.error
        end
    end
end

local function setup()
    assert(type(REPORT_ONLY) == "boolean", "SRVFAIL: REPORT_ONLY must be true or false")
    local tilt_mask = assert(mapping_value("Q_TILT_MASK"), "SRVFAIL: requires QuadPlane")
    assert(tilt_mask > 0 and tilt_mask < 4096, "SRVFAIL: invalid Q_TILT_MASK")

    local motors = {}
    for motor = 1, 12 do
        if (tilt_mask & (1 << (motor - 1))) ~= 0 then
            motors[#motors + 1] = motor_function(motor)
        end
    end
    assert(#motors == 2, "SRVFAIL: Q_TILT_MASK must select two motors")
    assert(#servo_config == 2, "SRVFAIL: configure two servos, left then right")

    local servos = {}
    local used_channels = {}
    local used_motors = {}
    local function use_channel(channel)
        assert(type(channel) == "number" and channel >= 1 and channel <= 32 and channel == math.floor(channel),
               "SRVFAIL: invalid output channel")
        assert(not used_channels[channel], "SRVFAIL: output channels must be distinct")
        used_channels[channel] = true
    end

    for i, config in ipairs(servo_config) do
        local channel, name, motor_channel = config[1], config[2], config[3]
        local min_angle, max_angle = config[4], config[5]
        use_channel(channel)
        -- Shared front/rear tilt, or the SRV_Channel tilt function for this side.
        local tilt_fn = mapping_value("SERVO" .. channel .. "_FUNCTION")
        local left = i == 1
        assert(tilt_fn == 41 or tilt_fn == 45 or tilt_fn == (left and 75 or 76) or tilt_fn == (left and 46 or 47),
               "SRVFAIL: wrong tilt function on SERVO" .. channel)

        use_channel(motor_channel)
        local fn = mapping_value("SERVO" .. motor_channel .. "_FUNCTION")
        assert(fn ~= nil and (fn == motors[1] or fn == motors[2]),
               "SRVFAIL: motor output not in Q_TILT_MASK")
        assert(not used_motors[fn], "SRVFAIL: motor functions must be distinct")
        used_motors[fn] = true

        assert(type(name) == "string" and #name > 0, "SRVFAIL: invalid servo name")
        assert(type(min_angle) == "number" and type(max_angle) == "number" and
               finite(min_angle) and finite(max_angle) and min_angle ~= max_angle,
               "SRVFAIL: invalid angle endpoints")

        servos[i] = servo(channel, name, motor_channel, min_angle, max_angle)
        gcs:send_text(MAV_SEVERITY.INFO, string.format("SRVFAIL: %s servo %u motor %u", name, channel, motor_channel))
    end
    return servos
end

-- Servos configured in the table at the top of this script
local auth_id = assert(arming:get_aux_auth_id(), "SRVFAIL: no arming authorisation ID")
arming:set_aux_auth_failed(auth_id, "SRVFAIL: setup incomplete; see Messages")
local servos = setup()
if REPORT_ONLY then
    gcs:send_text(MAV_SEVERITY.WARNING, "SRVFAIL: REPORT_ONLY enabled")
end

-- Read Q_M_PWM_MIN directly on each shutdown or renewal. The output protocol
-- must treat it as stop. Reversible DShot uses 1500 us for stop and 1000 us for full reverse.
local MOTOR_SHUT_DOWN_PWM = Parameter("Q_M_PWM_MIN")

-- Check only the flight mode here. Arming and servo checks are applied separately.
-- Assume a forward transition until unassisted forward flight has been observed.
local FWtransition = true
local function allow_motor_override()

    local VTOLMode = quadplane:in_vtol_mode()
    if VTOLMode then
        -- On leaving VTOL, wait for an unassisted update before allowing a shutdown.
        FWtransition = true
        return true
    end

    -- Forward flight
    local assisted = quadplane:in_assisted_flight()
    if FWtransition and not assisted then
        -- Assistance can turn off briefly during the physical transition.
        FWtransition = false
    end

    -- Allow shutdown if assistance resumes after that observation.
    return (not FWtransition) and assisted
end

-- A new Lua instance must validate its slots while disarmed before it can stop a motor.
local prearm_feedback_ok = false
local last_update_ms
local last_update_late = false
local last_armed
local overridden_motor
local last_override_ms
local last_hold_start_ms
local released_ms

local function release_motor_override()
    if overridden_motor == nil then
        return
    end
    -- A zero timeout still writes PWM. Preserve the current output in case the
    -- override already expired while scripting was delayed.
    local pwm = SRV_Channels:get_output_pwm_chan(overridden_motor)
    if pwm ~= nil then
        SRV_Channels:set_output_pwm_chan_timeout(overridden_motor, pwm, 0)
    end
    overridden_motor = nil
    last_override_ms = nil
    last_hold_start_ms = nil
    released_ms = millis()
end

local function set_motor_override(motor, start_ms, hold)
    -- Check both time spent in this callback (including the PWM lookup)
    -- and time since the previous override before renewing it.
    local pwm = motor ~= nil and MOTOR_SHUT_DOWN_PWM:get()
    local now_ms = millis()
    if (now_ms - start_ms):tofloat() > MAX_GAP_MS or
       (motor ~= nil and overridden_motor == motor and last_override_ms ~= nil and
        (now_ms - last_override_ms):tofloat() >= OVERRIDE_MS) then
        -- If the last callback deliberately withheld renewal and we're still
        -- on time, release the expired override without forgetting the jam.
        if last_hold_start_ms == nil or (now_ms - last_hold_start_ms):tofloat() > MAX_GAP_MS then
            last_update_ms = nil -- require fresh settling and failure detection
        end
        release_motor_override()
        return
    end
    if hold and (now_ms - last_override_ms):tofloat() < OVERRIDE_MS then
        last_hold_start_ms = start_ms
        return
    end
    if overridden_motor ~= nil and overridden_motor ~= motor then
        -- Release the previous side and leave time for the main loop to apply it
        -- before stopping the other side. Never overlap two motor overrides.
        release_motor_override()
        return
    end
    if pwm and (released_ms == nil or (now_ms - released_ms):tofloat() > OVERRIDE_MS) then
        SRV_Channels:set_output_pwm_chan_timeout(motor, pwm, OVERRIDE_MS)
        overridden_motor = motor
        last_override_ms = now_ms
        last_hold_start_ms = nil
    end
end

-- Main update function
local function update()

    local start_ms = millis()
    local armed = arming:is_armed()
    local dt_ms = last_update_ms and (start_ms - last_update_ms):tofloat() or 0
    local late = dt_ms > MAX_GAP_MS
    -- Only an existing shutdown can bridge one late callback. Check the
    -- actual time since the last override again immediately before renewal.
    local reset = last_update_ms == nil or armed ~= last_armed or
                  (late and (overridden_motor == nil or last_update_late or dt_ms >= OVERRIDE_MS))
    if not REPORT_ONLY and armed and not last_armed and not prearm_feedback_ok then
        gcs:send_text(MAV_SEVERITY.WARNING, "SRVFAIL: report only until disarmed checks pass")
    end
    last_update_ms = start_ms
    last_update_late = late
    last_armed = armed

    if reset then
        -- A timing or arming reset clears even a confirmed fault and releases
        -- the motor until detection completes again. Telemetry loss alone
        -- preserves a confirmed fault.
        FWtransition = true
        for _, s in ipairs(servos) do
            s.reset()
        end
    end

    -- Assume servos are active when armed, including on boards without a safety switch.
    local active = armed or not SRV_Channels:get_safety_state()

    -- Update each of the servos
    local feedback_error
    for _, s in ipairs(servos) do
        s.update(active, dt_ms)
        if not s.feedback_valid then
            feedback_error = feedback_error or s.feedback_error
        end
        s.log()
    end
    -- Track transition history even when motor shutdown is disabled.
    local check_failsafe = allow_motor_override()

    logger:write("SFD","allowStop,VTOLMode,Assist,Dt","BBBf",
        check_failsafe,
        quadplane:in_vtol_mode(),
        quadplane:in_assisted_flight(),
        dt_ms
    )

    local mapping_error = check_mapping()
    if not armed then
        feedback_error = mapping_error or feedback_error
        prearm_feedback_ok = feedback_error == nil
        if feedback_error then
            arming:set_aux_auth_failed(auth_id, feedback_error)
        else
            arming:set_aux_auth_passed(auth_id)
        end
    elseif mapping_error and prearm_feedback_ok then
        prearm_feedback_ok = false
        gcs:send_text(MAV_SEVERITY.WARNING, mapping_error)
    end
    if mapping_error then
        -- Even a zero-timeout release writes PWM. Let any existing override expire.
        -- Forget it now so restoring the mapping cannot cancel a later override.
        overridden_motor = nil
        last_override_ms = nil
        last_hold_start_ms = nil
        return update, PERIOD_MS
    end

    local motor, hold
    if not REPORT_ONLY and armed and prearm_feedback_ok and check_failsafe and not reset then
        -- Only one motor may be stopped at a time.
        for i, s in ipairs(servos) do
            local other_servo = 3 - i
            motor, hold = s.check_failsafe(servos[other_servo], overridden_motor, late)
            if motor ~= nil or hold then
                break
            end
        end
    end

    if late and not reset and motor == nil and not hold then
        -- The previous shutdown no longer qualifies for the short gap exception.
        last_update_ms = nil
    end
    set_motor_override(motor, start_ms, hold)

    -- Request the next update in 20 ms. Actual callback spacing can vary.
    return update, PERIOD_MS
end

return update, PERIOD_MS
