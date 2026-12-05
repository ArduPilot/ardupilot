-- A script for detecting servo failure.
-- A simple slew limited servo model is used.
-- Error is triggered if reported value deviates from the predicted value by more
-- than a given angle for more than a given time
-- A motor number can be optionally passed which will be shutdown if the servo fails
-- Warning messages are emitted on state change; a failed side is only stopped while the other servo is healthy

-- Configuration: exactly two rows, left then right. Edit this table for your aircraft.
-- Servo and motor channels are 1-based SERVO output numbers (1 to 32), not motor numbers.
-- Set a motor channel to nil to report that servo's failures without stopping its motor.
-- Angles are measured feedback in degrees at SERVOx_MIN and SERVOx_MAX, respectively.
-- Calibrate each servo separately; SERVOx_REVERSED does not swap these raw PWM endpoints.
-- Restart scripting or reboot after editing. See ServoFailDetect.md for setup details.
local servo_config = {
    -- Servo   Name          Motor   Angle at MIN   Angle at MAX
    {  15,     "Left Tilt",   nil,        -57.5,          57.5 },
    {  16,     "Right Tilt",  nil,        -57.5,          57.5 },
}

-- On firmware without a position timestamp, enable motor shutdown only after
-- verifying that both slots receive exclusively DroneCAN actuator Status.
local LEGACY_POSITION_ONLY = false

-- If telem has not been seen for this amount of time then the servo is not connected
local TIMEOUT_MS = uint32_t(1000)

-- Expected rate of change PWM us per second
local EXPECTED_SLEW_RATE_US_PER_SECOND = 500

-- Allowable error as a percentage of the calibrated range
local ERROR_PERCENT = 14

-- A position error must exceed the angle threshold for this long before the servo is marked stuck.
local ERROR_MS = uint32_t(2000)

local PERIOD_MS = 20
local MAX_GAP_MS = 100
-- Hold shutdown across the longest accepted callback gap (100 ms), with one
-- update period (20 ms) of margin to renew it before the motor output resumes.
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

-- Matches SRV_Channel::get_motor_function(), with 1-based motor numbers here.
local function motor_function(motor)
    if motor <= 8 then
        return 32 + motor
    end
    return 73 + motor -- Motor9 through Motor12
end

---create a servo object to manage a single servo
---@param channel integer -- channel number of the servo (1 to 32)
---@param name string -- name to report as
---@param motorChannel integer|nil -- optional channel number of motor which is connected to servo (1 to 32)
---@param min_angle number -- angle feedback value that is expected at SERVOx_PWM_MIN
---@param max_angle number -- angle feedback value that is expected at SERVOx_PWM_MAX
---@return table -- servo object
local function servo(channel, name, motorChannel, min_angle, max_angle)
    assert((channel >= 1) and (channel <= 32), "Invalid servo channel")
    if motorChannel ~= nil then
        assert((motorChannel >= 1) and (motorChannel <= 32), "Invalid motor channel")
    end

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
        max_error = nil,
        loss_ms = nil,
        last_telem_ms = nil,
    }

    -- Look up servo endpoints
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

    local function reset_position()
        self.pwm = nil
        self.pos = nil
        self.stuck_ms = nil
        self.last_telem_ms = nil
    end

    self.reset = function ()
        reset_position()
        self.state = state.inactive
        self.activation_ms = nil
        self.loss_ms = nil
    end

    --- helper function for disconnection
    self.disconnected = function (now_ms)

        local failed = (self.state == state.stuck) or (self.state == state.disconnected)
        reset_position()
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
                -- Older firmware shares a clock with circuit-status and temperature
                -- updates. Neither servo may authorize a cut with an ambiguous slot.
                self.feedback_valid = false
                self.feedback_error = mixed_updates
                if not self.mixed_updates then
                    gcs:send_text(MAV_SEVERITY.WARNING, mixed_updates)
                    self.mixed_updates = true
                end
                self.reset()
                return
            else
                self.legacy_clock = true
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
            self.pwm = nil
        end

        if not self.feedback_valid then
            self.disconnected(now_ms)
            return
        end

        -- Valid data from servo
        if not self.connected and
           (self.state ~= state.stuck) and (self.state ~= state.disconnected) then
            self.activation_ms = now_ms
            self.state = state.inactive
        end
        self.connected = true
        self.loss_ms = nil

        -- Get the PWM for the channel
        local pwm = SRV_Channels:get_output_pwm_chan(channel)

        if (pwm == nil) or (pwm <= 0) then
            -- Without a valid command the position model cannot track the servo.
            self.reset()
            return
        end

        -- Seed the expected PWM from the first command, then apply the slew limit.
        if self.pwm == nil then
            self.pwm = pwm
        else
            local max_change = EXPECTED_SLEW_RATE_US_PER_SECOND * dt_ms * 0.001
            self.pwm = constrain(pwm, self.pwm - max_change, self.pwm + max_change)
        end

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

        -- Calculate the expected angle
        self.pos = ((self.pwm - pwm_min) * self.scale) + self.offset

        -- Repeated reads of one telemetry sample must not confirm a failure.
        if self.last_telem_ms ~= nil and last_ms == self.last_telem_ms then
            return
        end
        self.last_telem_ms = last_ms

        -- Check error
        local stuck = math.abs(pos - self.pos) > self.max_error

        -- no error
        if stuck == false then
            -- All good, reset stuck timer
            self.stuck_ms = nil
            self.state = state.active
            return
        end

        -- Error and already in correct state
        if self.state == state.stuck then
            return
        end

        -- Start stuck timer
        if self.stuck_ms == nil then
            self.stuck_ms = now_ms
            return
        end

        -- Check if stuck timeout has elapsed
        if (now_ms - self.stuck_ms) > ERROR_MS then
            self.state = state.stuck
            gcs:send_text(MAV_SEVERITY.ERROR, name .. " servo stuck")
        end

    end

    self.healthy = function ()
        return self.connected and (self.state == state.active) and
               (self.last_telem_ms ~= nil) and (self.stuck_ms == nil)
    end

    -- Check if motor should be shutdown, only called when armed
    self.check_failsafe = function (other)

        -- Nothing to do unless this servo has failed and the other is healthy
        local failed = (self.state == state.stuck) or (self.state == state.disconnected)
        if not failed or not other.healthy() then
            return
        end

        -- Need a motor to stop
        if motorChannel == nil then
            return
        end

        return motorChannel - 1

    end

    -- Write a log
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

        if motor_channel ~= nil then
            use_channel(motor_channel)
            local fn = mapping_value("SERVO" .. motor_channel .. "_FUNCTION")
            assert(fn ~= nil and (fn == motors[1] or fn == motors[2]),
                   "SRVFAIL: motor output not in Q_TILT_MASK")
            assert(not used_motors[fn], "SRVFAIL: motor functions must be distinct")
            used_motors[fn] = true
        end

        assert(type(name) == "string" and #name > 0, "SRVFAIL: invalid servo name")
        assert(type(min_angle) == "number" and type(max_angle) == "number" and
               finite(min_angle) and finite(max_angle) and min_angle ~= max_angle,
               "SRVFAIL: invalid angle endpoints")

        servos[i] = servo(channel, name, motor_channel, min_angle, max_angle)
        gcs:send_text(MAV_SEVERITY.INFO, string.format("SRVFAIL: %s servo %u motor %s",
                      name, channel, motor_channel and tostring(motor_channel) or "none"))
    end
    return servos
end

-- Servos configured in the table at the top of this script
local auth_id = assert(arming:get_aux_auth_id(), "SRVFAIL: no arming authorisation ID")
arming:set_aux_auth_failed(auth_id, "SRVFAIL: setup incomplete; see Messages")
local servos = setup()
local motors_configured = servo_config[1][3] ~= nil or servo_config[2][3] ~= nil

-- The motor protocol must interpret this raw PWM as stop. Reversible DShot
-- uses 1500 us for stop and 1000 us for full reverse.
local MOTOR_SHUT_DOWN_PWM = Parameter("Q_M_PWM_MIN")

-- Return true if motor override is allowed
-- Assume a forward transition until unassisted forward flight has been observed.
local FWtransition = true
local function allow_motor_override()

    local VTOLMode = quadplane:in_vtol_mode()
    if VTOLMode then
        -- Next time were in FW it will be a forward transition
        FWtransition = true

        -- Motor override is always allowed
        return true
    end

    -- Forward flight
    local assisted = quadplane:in_assisted_flight()
    if FWtransition and not assisted then
        -- Once were not in assisted flight then the transition is complete
        FWtransition = false
    end

    -- Allow if assisted flight is re-entered after the transition is complete
    return (not FWtransition) and assisted
end

-- A new Lua instance must validate its slots while disarmed before it can stop a motor.
local prearm_feedback_ok = false
local last_update_ms
local last_armed
local overridden_motor
local last_override_ms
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
    released_ms = millis()
end

local function set_motor_override(motor, start_ms)
    -- Include the PWM lookup in the deadline check before issuing a shutdown.
    local pwm = motor ~= nil and MOTOR_SHUT_DOWN_PWM:get()
    local now_ms = millis()
    if (now_ms - start_ms):tofloat() > MAX_GAP_MS or
       (motor ~= nil and overridden_motor == motor and last_override_ms ~= nil and
        (now_ms - last_override_ms):tofloat() >= OVERRIDE_MS) then
        last_update_ms = nil -- require fresh settling and failure detection
        release_motor_override()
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
    end
end

-- Main update function
local function update()

    local start_ms = millis()
    local armed = arming:is_armed()
    local dt_ms = last_update_ms and (start_ms - last_update_ms):tofloat() or 0
    local reset = last_update_ms == nil or dt_ms > MAX_GAP_MS or armed ~= last_armed
    if armed and not last_armed and not prearm_feedback_ok then
        gcs:send_text(MAV_SEVERITY.WARNING, "SRVFAIL: report only until disarmed checks pass")
    end
    last_update_ms = start_ms
    last_armed = armed

    if reset then
        -- Timing or arming history was lost. Reconfirm even an earlier failure
        -- before stopping a motor. Telemetry loss alone preserves a confirmed fault.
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
        elseif s.legacy_clock and motors_configured and not LEGACY_POSITION_ONLY then
            feedback_error = feedback_error or "SRVFAIL: verify legacy position source"
        end
        s.log()
    end
    -- Run check continually so it can track state changes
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
        return update, PERIOD_MS
    end

    local motor
    if armed and prearm_feedback_ok and check_failsafe and not reset then
        -- Run failsafe checks. A failed servo can only stop its motor while the
        -- other servo is healthy, so both motors can never be stopped.
        for i, s in ipairs(servos) do
            local other_servo = 3 - i
            motor = motor or s.check_failsafe(servos[other_servo])
        end
    end

    set_motor_override(motor, start_ms)

    -- Run at 50Hz
    return update, PERIOD_MS
end

return update, PERIOD_MS
