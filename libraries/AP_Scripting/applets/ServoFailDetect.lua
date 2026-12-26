-- quadplane tilt monitor applet. Disables motors when corresponding
-- tilt servo fails. See separate documentation for details,
-- limitations and commissioning instructions.

-- Only enable motor stops after completing the commissioning checks.
local REPORT_ONLY = true

-- One-based outputs, left then right. Motor is the output paired with that tilt.
-- Measure angles at the raw PWM endpoints. See the commissioning checks in ServoFailDetect.md.
local servo_config = {
    -- Servo   Name          Motor   Angle at MIN   Angle at MAX
    {  15,     "Left Tilt",    11,        -57.5,          57.5 },
    {  16,     "Right Tilt",   13,        -57.5,          57.5 },
}

-- Required tilt PWM endpoints in microseconds.
local PWM_MIN, PWM_MAX = 1000, 2000
-- Maximum speed of the modelled servo in microseconds of PWM per second.
local EXPECTED_SLEW_RATE_US_PER_SECOND = 500
-- Allowable position error as a percentage of each servo's calibrated travel.
local ERROR_PERCENT = 14
-- Additional clearance beyond the physical yaw limits for calibration and overshoot.
-- Verify this percentage of full servo travel during commissioning.
local YAW_MARGIN_PERCENT = 2
-- Allow one full model travel after a reset.
local SETTLE_MS = (PWM_MAX - PWM_MIN) * 1000 / EXPECTED_SLEW_RATE_US_PER_SECOND
-- Maximum age of position feedback, including during pre-arm checks.
local POSITION_TIMEOUT_MS = 1000
-- Require sustained evidence to confirm a failure or recovery.
local CONFIRM_MS = 2000
-- Poll the latest position at the recommended 50 Hz Status rate.
local PERIOD_MS = 20
-- Maximum delay within an update or between starts without a previous stop.
local MAX_GAP_MS = 100
-- Allow one extra update period to renew a motor stop.
local OVERRIDE_MS = MAX_GAP_MS + PERIOD_MS
-- MAVLink message severities.
local ERROR, WARNING, INFO = 3, 4, 6

-- Withhold approval even if setup fails part way through.
local auth = assert(arming:get_aux_auth_id(), "SRVFAIL: no arming authorisation ID")
arming:set_aux_auth_failed(auth, "SRVFAIL: setup incomplete; see Messages")
assert(type(REPORT_ONLY) == "boolean", "SRVFAIL: invalid REPORT_ONLY")

local required = {
    Q_TILT_ENABLE = 1, Q_TILT_TYPE = 2, Q_TILT_MASK = 0, Q_TILT_FIX_GAIN = 0,
    Q_M_PWM_TYPE = 0, Q_M_PWM_MIN = 1000,
}

local function output_prefix(channel)
    assert(math.type(channel) == "integer" and channel >= 1 and channel <= 32, "SRVFAIL: invalid output")
    local prefix = "SERVO" .. channel .. "_"
    assert(not required[prefix .. "FUNCTION"], "SRVFAIL: duplicate output")
    return prefix
end

-- Q_TILT_MASK uses logical motors. Motor1..8 and Motor9..12 have separate function ranges.
local function motor_bit(fn)
    if fn >= 33 and fn <= 40 then
        return 1 << (fn - 33)
    end
    if fn >= 82 and fn <= 85 then
        return 1 << (8 + fn - 82)
    end
    error("SRVFAIL: expected Motor1 to Motor12")
end

local Servo = {}
Servo.__index = Servo

-- Build one tilt monitor and register its servo and motor output checks.
local function servo(config, tilt_function)
    local channel, name, motor, min_angle, max_angle = table.unpack(config)
    local tilt_prefix = output_prefix(channel)
    required[tilt_prefix .. "FUNCTION"] = tilt_function
    required[tilt_prefix .. "MIN"] = PWM_MIN
    required[tilt_prefix .. "MAX"] = PWM_MAX
    local reversed = assert(param:get(tilt_prefix .. "REVERSED"))
    required[tilt_prefix .. "REVERSED"] = reversed

    local motor_prefix = output_prefix(motor)
    local motor_function = assert(param:get(motor_prefix .. "FUNCTION"), "SRVFAIL: missing motor output")
    local bit = motor_bit(motor_function)
    assert((required.Q_TILT_MASK & bit) == 0, "SRVFAIL: duplicate motor function")
    required.Q_TILT_MASK = required.Q_TILT_MASK | bit
    required[motor_prefix .. "FUNCTION"] = motor_function
    required[motor_prefix .. "REVERSED"] = 0

    assert(type(name) == "string" and #name > 0, "SRVFAIL: invalid servo name")
    assert(type(min_angle) == "number" and type(max_angle) == "number", "SRVFAIL: missing servo angles")
    local travel = max_angle - min_angle
    assert(math.abs(travel) > 0 and math.abs(travel) < math.huge, "SRVFAIL: invalid servo angles")
    -- DroneCAN Status encodes radians as float16. Allow one rounding step
    -- at the largest angle, including the minimum step for subnormal values.
    local yaw_margin = math.abs(travel) * YAW_MARGIN_PERCENT * 0.01
    local max_abs_angle = math.max(math.abs(min_angle), math.abs(max_angle)) + yaw_margin
    yaw_margin = yaw_margin + math.max(max_abs_angle / 1024, math.deg(2^-24))
    gcs:send_text(INFO, string.format("SRVFAIL: %s servo %u motor %u", name, channel, motor))
    return setmetatable({
        name = name, channel = channel - 1, motor = motor - 1,
        min_angle = min_angle, travel = travel, reversed = reversed ~= 0,
        tolerance_deg = math.abs(travel) * ERROR_PERCENT * 0.01, yaw_margin = yaw_margin,
        missing = string.format("SERVO%u slot %u: no fresh position", channel, channel - 1),
    }, Servo)
end

assert(#servo_config == 2, "SRVFAIL: configure two servos")
local left_servo = servo(servo_config[1], 75)
local right_servo = servo(servo_config[2], 76)

local parameters = {}
for name, value in pairs(required) do
    assert(param:get(name) == value, "SRVFAIL: check " .. name)
    parameters[name] = Parameter(name)
end

local function configuration_error()
    for name, parameter in pairs(parameters) do
        if parameter:get() ~= required[name] then
            return "SRVFAIL: " .. name .. " changed"
        end
    end
end

-- Plane 4.7 shares one timestamp across all fields. Actuator Status
-- supplies only position, force, speed and duty cycle. Zero is data too.
local function mixed_sources(t)
    return t:command_position() or t:current() or t:voltage() or t:status_flags() or
           t:motor_temperature_cdeg() or t:pcb_temperature_cdeg()
end

-- Check the sample at the time of use, as logging and parameter reads can delay a decision.
function Servo:position_valid(now_ms)
    return self.position ~= nil and math.abs(self.position) < math.huge and
           (now_ms - self.sample_ms):tofloat() <= POSITION_TIMEOUT_MS
end

-- Status codes for the SCHK message.
local UNKNOWN, HEALTHY, STUCK, DISCONNECTED, SUSPECT, MISSING = 0, 1, 2, 3, 4, 5

-- Keep a latched fault for logging, but require new evidence before a first stop.
function Servo:invalidate_evidence(stamp)
    self.state = UNKNOWN
    self.since_ms = nil
    self.recovery_ms = nil
    self.valid_since_ms = nil
    self.rejected_ms = stamp
end

-- Take one position and timestamp from the same telemetry slot snapshot.
function Servo:sample()
    local t = servo_telem:get_telem(self.channel)
    if not t then
        return nil, nil
    end
    local stamp
    if t.last_position_ms then
        stamp = t:last_position_ms()
    elseif mixed_sources(t) then
        -- Latch the pre-arm failure even if the other source disappears.
        if not self.unsupported then
            self.unsupported = string.format("SERVO%u: need position timestamp", self.channel + 1)
            gcs:send_text(WARNING, self.unsupported)
        end
        return nil, nil
    else
        stamp = t:last_update_ms()
    end
    local angle = t:measured_position()
    if angle and (angle ~= angle or math.abs(angle) == math.huge) then
        angle = nil
    end
    if stamp and stamp == self.sample_ms and angle ~= self.sample_angle then
        -- Two reports in one millisecond disagree. The first can no
        -- longer justify a new stop on either side, and the correction
        -- cannot count as another observation. Keep any latched fault.
        self:invalidate_evidence(stamp)
    end
    return stamp, angle
end

-- Leave position unset if feedback is missing, stale or unreliable.
function Servo:read_position()
    self.sample_ms, self.sample_angle = self:sample()
    self.position = nil
    -- Do not reuse a stale or disputed report, even after millis() wraps.
    if self.sample_ms == self.rejected_ms then
        return
    end
    self.rejected_ms = nil
    self.position = self.sample_angle
    if self.position and not self:position_valid(millis()) then
        self.rejected_ms = self.sample_ms
        self.position = nil
    end
end

-- Both observations must miss the whole demand range on the same side.
local function same_side(a, b, low, high)
    return (a < low and b < low) or (a > high and b > high)
end

-- Accept newer feedback that still supports the diagnosed pair.
function Servo:sample_unchanged()
    local stamp, angle = self:sample()
    -- Lost or delayed reports can span several callbacks. Treat the
    -- first report after an outage as new evidence even at the same angle.
    local advancing = stamp and (not self.sample_ms or
                      (stamp ~= self.sample_ms and (stamp - self.sample_ms):tofloat() < 2147483648.0))
    local newer = advancing and self.position ~= nil and self:position_valid(millis())
    local same = angle == self.sample_angle
    local tracking = newer and self:tracks_demand(angle)
    if newer and self.failure and tracking then
        -- This may be recovery. Credit it on the next callback, but do
        -- not use an unprocessed report to justify a stop now.
        if self.state ~= HEALTHY then
            self:invalidate_evidence(stamp)
            self.rejected_ms = nil
        end
        self.sample_ms, self.sample_angle = stamp, angle
        return false
    end
    -- A vibrating jam can change by a float16 step on every reread.
    -- Keep corroborating evidence without counting a second observation.
    local corroborates = newer and angle and not tracking and
                         (self.state == STUCK or self.state == SUSPECT) and
                         same_side(self.position, angle, self.demand_min, self.demand_max)
    if (stamp == self.sample_ms and same) or
       (newer and (same or corroborates or (tracking and self.state == HEALTHY))) then
        if newer then
            -- Retain this report so a later correction at the same
            -- timestamp is not mistaken for a distinct observation.
            self.sample_ms = stamp
            self.sample_angle, self.position = angle, angle
        end
        return not self.unsupported
    end
    self:invalidate_evidence(stamp)
    if advancing then
        -- Defer this callback, then process the report once on the next
        -- callback. Keep its angle to detect a correction at this stamp.
        self.sample_ms, self.sample_angle = stamp, angle
        self.rejected_ms = nil
    end
    return false
end

-- Convert PWM to degrees using this servo's calibrated endpoints.
function Servo:angle(pwm)
    return self.min_angle + (pwm - PWM_MIN) * self.travel / (PWM_MAX - PWM_MIN)
end

-- Seed the model from the first demand, then limit how fast it follows changes.
function Servo:update_model(pwm, dt_ms)
    self.demand = self:angle(pwm)
    local step = EXPECTED_SLEW_RATE_US_PER_SECOND * dt_ms * 0.001
    local previous = self.model_pwm or pwm
    self.model_pwm = math.max(previous - step, math.min(previous + step, pwm))
end

-- Check one angle against both current demand and the slew model.
function Servo:tracks_demand(angle)
    return angle ~= nil and self.model_pwm ~= nil and
           (math.abs(angle - self.demand) <= self.tolerance_deg or
            math.abs(angle - self:angle(self.model_pwm)) <= self.tolerance_deg)
end

-- Accept feedback within tolerance of either the current demand or the model.
function Servo:matches_demand()
    return self:tracks_demand(self.position)
end

-- Keep reporting the confirmed failure until recovery, even while the
-- current evidence no longer warrants starting a new stop.
function Servo:status()
    return self.failure or self.state
end

-- Restart settling and discard pending evidence, optionally retaining a confirmed failure.
function Servo:reset(keep_failure)
    if not keep_failure then
        self.failure = nil
    end
    self.state = UNKNOWN
    self.model_pwm = nil
    self.started_ms = nil
    self.valid_since_ms = nil
    self.settled = false
    self.since_ms = nil
    self.recovery_ms = nil
    self.last_sample_ms = self.sample_ms
end

-- Confirm a persistent fault after settling. A change of fault type restarts the timer.
function Servo:confirm(state, now_ms)
    if self.state ~= state then
        self.state = state
        self.since_ms = now_ms
    end
    if self.settled and (now_ms - self.since_ms):tofloat() > CONFIRM_MS then
        self.state = state == MISSING and DISCONNECTED or STUCK
        self.failure = self.state
        self.since_ms = nil
    end
end

local yaw_angle = Parameter("Q_TILT_YAW_ANGLE")
local fixed_angle = Parameter("Q_TILT_FIX_ANGLE")
local wing_flap = Parameter("Q_TILT_WING_FLAP")
local tilt_max = Parameter("Q_TILT_MAX")
local rate_up = Parameter("Q_TILT_RATE_UP")
local rate_down = Parameter("Q_TILT_RATE_DN")
local current_tilt = 0
local previous_tilt = 0

-- Cover tracking error around the observed command and, separately, yaw
-- excursions which may fall entirely between callbacks.
function Servo:demand_range()
    local low = self.demand - self.tolerance_deg
    local high = self.demand + self.tolerance_deg
    local yaw = yaw_angle:get()
    -- Plane suppresses yaw above Q_TILT_MAX. Require both ends of
    -- the interval to be clear by a full renewal interval of slew,
    -- including Plane's fast forward rate. Fixed-wing mixing is disabled.
    local slew_margin = math.max(90, rate_up:get(), rate_down:get()) * OVERRIDE_MS * 0.001
    if yaw == 0 or math.min(previous_tilt, current_tilt) * 90 > tilt_max:get() + slew_margin then
        return low, high
    end
    -- Tiltrotor::vectoring() adds up to one yaw offset either side of the base.
    local scale = 1000 / (90 + yaw + fixed_angle:get())
    local offset = yaw * scale
    local base = current_tilt * 90 * scale + offset
    if self.reversed then
        base = 1000 - base
    end
    local a = self:angle(PWM_MIN + math.floor(math.max(0, base - offset)))
    local b = self:angle(PWM_MIN + math.ceil(math.min(1000, base + offset)))
    return math.min(low, math.min(a, b) - self.yaw_margin), math.max(high, math.max(a, b) + self.yaw_margin)
end

-- Track commands on every callback while suspect. Only fresh reports count as evidence.
function Servo:check_mismatch(now_ms, fresh)
    local low, high = self:demand_range()
    if self.state == STUCK then
        if not self:matches_demand() and same_side(self.previous_position, self.position, low, high) then
            self.previous_position = self.position
            self.demand_min, self.demand_max = low, high
            return
        end
        -- A command crossing can invalidate a first stop even if the
        -- next position has not arrived. Keep the failure latched.
        self.state = UNKNOWN
        if not fresh then
            return
        end
    end
    if self.state == SUSPECT then
        self.demand_min = math.min(self.demand_min, low)
        self.demand_max = math.max(self.demand_max, high)
        if not fresh then
            return
        end
        -- Include both boundary demands, so consecutive intervals must agree
        -- on the direction of the error at their shared measurement.
        self.ambiguous = not same_side(self.previous_position, self.position, self.demand_min, self.demand_max)
        if self.ambiguous then
            self.since_ms = now_ms
        end
    else
        self.ambiguous = false
    end
    self.previous_position = self.position
    self.demand_min, self.demand_max = low, high
    self:confirm(SUSPECT, now_ms)
end

-- Require sustained agreement with the actual demand across fresh reports.
function Servo:check_recovery(now_ms, fresh)
    -- Passing the jammed angle with the model alone cannot restore thrust.
    local match = self.position and math.abs(self.position - self.demand) <= self.tolerance_deg
    if not match then
        self.recovery_ms = nil
    elseif fresh then
        self.recovery_ms = self.recovery_ms or now_ms
        if (now_ms - self.recovery_ms):tofloat() > CONFIRM_MS then
            self.failure = nil
            self.recovery_ms = nil
        end
    end
end

-- Advance the model and update servo health from the latest feedback.
function Servo:update(now_ms, dt_ms)
    local pwm = SRV_Channels:get_output_pwm_chan(self.channel)
    if not pwm or pwm <= 0 then
        self:reset(true)
        return
    end
    self:update_model(pwm, dt_ms)
    self.started_ms = self.started_ms or now_ms
    self.settled = self.settled or (now_ms - self.started_ms):tofloat() > SETTLE_MS
    self.valid_since_ms = self.position and (self.valid_since_ms or now_ms)
    local fresh = self.sample_ms ~= self.last_sample_ms
    self.last_sample_ms = self.sample_ms

    -- Track fresh evidence independently of recovery. A yaw reversal
    -- can interrupt recovery without proving a new failure.
    if self.failure then
        self:check_recovery(now_ms, fresh)
    end
    if not self.position then
        if self.state ~= DISCONNECTED then
            self:confirm(MISSING, now_ms)
        end
    elseif not self.settled and not self.failure then
        self.state = UNKNOWN
    elseif fresh and self:matches_demand() then
        self.state = HEALTHY
        self.since_ms = nil
    elseif fresh or self.state == SUSPECT or self.state == STUCK then
        self:check_mismatch(now_ms, fresh)
    end
end

-- Timing resets discard pending evidence, but remember confirmed faults.
local forward_flight = false
local previous_forward = false
local last_start_ms, last_armed
local last_stopped
local wrote_last_update = false

local function reset(keep_failures)
    left_servo:reset(keep_failures)
    right_servo:reset(keep_failures)
    forward_flight = false
    previous_forward = false
    current_tilt = 0
    wrote_last_update = false
end

-- Require two consecutive fully forward, unassisted observations.
-- Mode entry can briefly look unassisted and VTOL tilt can already
-- meet the forward threshold with flaps.
local function mode_allows_stop(vtol, assisted)
    if vtol then
        forward_flight = false
        previous_forward = false
        return true
    end
    -- Allow for float rounding when Plane scales the tilt fraction by 1000.
    local forward = not assisted and current_tilt >= 1 - wing_flap:get() / 90 - 2e-7
    if forward and previous_forward then
        forward_flight = true
    end
    previous_forward = forward
    return forward_flight and assisted
end

-- Starting a stop requires a current fault and a healthy opposite tilt.
function Servo:needs_stop(now_ms, other)
    if not self.failure or other:status() ~= HEALTHY or
       not other:position_valid(now_ms) or not other:matches_demand() then
        return false
    end
    if self.state == DISCONNECTED then
        -- After a common outage, the first returning stream must not
        -- immediately authorise a stop on the side still waiting for data.
        return other.valid_since_ms and (now_ms - other.valid_since_ms):tofloat() > CONFIRM_MS
    end
    -- A jam report can expire during logging or parameter checks.
    return self.state == STUCK and self:position_valid(now_ms)
end

local function servo_to_stop(now_ms)
    -- A second failure cannot establish recovery of the stopped side.
    -- Keep the one live stop until that tilt proves recovery.
    if wrote_last_update then
        return last_stopped.failure and last_stopped or nil
    end
    if not (left_servo.settled and right_servo.settled) then
        return nil
    end
    if left_servo:needs_stop(now_ms, right_servo) then
        return left_servo
    end
    if right_servo:needs_stop(now_ms, left_servo) then
        return right_servo
    end
end

-- Stop the paired motor and quarantine a write delayed past its deadline.
function Servo:apply_stop(now_ms)
    local renewing = wrote_last_update
    local previous_write_ms = self.last_write_ms

    SRV_Channels:set_output_pwm_chan_timeout(self.motor, required.Q_M_PWM_MIN, OVERRIDE_MS)
    local write_ms = millis()
    -- The firmware may have received a new relative timeout after the
    -- previous one expired. Limit that delayed write to one pulse.
    local overdue = (write_ms - now_ms):tofloat() > MAX_GAP_MS or
                    (renewing and (write_ms - previous_write_ms):tofloat() >= OVERRIDE_MS)
    self.last_write_ms = write_ms
    last_stopped = self
    wrote_last_update = not overdue
    if overdue then
        reset(true)
    end
end

-- Announce only changes that survived the callback timing checks.
function Servo:report(previous)
    if self.failure == previous then
        return
    end
    if self.failure then
        gcs:send_text(ERROR, self.name .. (self.failure == DISCONNECTED and " servo disconnected" or " servo stuck"))
    else
        gcs:send_text(INFO, self.name .. " servo recovered")
    end
end

-- Log the model angle, feedback validity and health state in SCHK.
function Servo:log()
    local expected = self.model_pwm and self:angle(self.model_pwm) or 0/0
    logger:write("SCHK", "channel,expectedPos,connected,state,ambiguous,evidence", "BfBBBB", "#d----", "------",
                 self.channel, expected, self.position ~= nil, self:status(), self.state == SUSPECT and self.ambiguous, self.state)
end

-- A script started while armed has never passed its disarmed checks.
local approved = false
if REPORT_ONLY then
    gcs:send_text(WARNING, "SRVFAIL: REPORT_ONLY enabled")
end

local function check_prearm(reason, now_ms, overrun)
    reason = reason or (overrun and "SRVFAIL: update delayed")
                    or (not left_servo:position_valid(now_ms) and left_servo.missing)
                    or (not right_servo:position_valid(now_ms) and right_servo.missing)
    approved = not reason
    if reason then
        arming:set_aux_auth_failed(auth, reason)
    else
        arming:set_aux_auth_passed(auth)
    end
end

-- Read both sides, update both diagnoses, then decide once.
local function update()
    local start_ms = millis()
    local armed = arming:is_armed()
    if armed and not last_armed and not approved and not REPORT_ONLY then
        gcs:send_text(WARNING, "SRVFAIL: report only until disarmed checks pass")
    end
    local dt_ms = last_start_ms and (start_ms - last_start_ms):tofloat() or 0
    -- Only a previously written stop has the extra tick of renewal margin.
    local late = dt_ms > MAX_GAP_MS and not (wrote_last_update and dt_ms < OVERRIDE_MS)
    left_servo:read_position()
    right_servo:read_position()
    -- Don't evaluate delayed feedback against a pre-stall timestamp.
    late = late or (millis() - start_ms):tofloat() > MAX_GAP_MS
    local unsupported = left_servo.unsupported or right_servo.unsupported
    local active = armed or not SRV_Channels:get_safety_state()
    if armed ~= last_armed or not active or unsupported then
        reset(false)
    elseif late then
        reset(true)
    end
    last_start_ms, last_armed = start_ms, armed
    local previous_left, previous_right = left_servo.failure, right_servo.failure
    local previous_stop_failure = last_stopped and last_stopped.failure
    if active and not late and not unsupported then
        -- Tiltrotor::slew() sets k_motor_tilt (41) to 1000 times current_tilt.
        previous_tilt = current_tilt
        current_tilt = math.max(0, math.min(1, SRV_Channels:get_output_scaled(41) * 0.001))
        left_servo:update(start_ms, dt_ms)
        right_servo:update(start_ms, dt_ms)
    end

    local vtol = quadplane:in_vtol_mode()
    local assisted = quadplane:in_assisted_flight()
    local allowed = not late and mode_allows_stop(vtol, assisted)
    logger:write("SFD", "allowStop,VTOLMode,Assist,Dt", "BBBf", allowed, vtol, assisted, dt_ms)

    -- Check elapsed time after both diagnoses, mode logging and the final parameter check.
    local reason = unsupported or configuration_error()
    -- The two CAN slots are read separately. Recheck the pair before
    -- starting a stop, and the recovering side before ending a live stop.
    local consistent = true
    if wrote_last_update and not last_stopped.failure then
        if not last_stopped:sample_unchanged() or not last_stopped.position or
           math.abs(last_stopped.position - last_stopped.demand) > last_stopped.tolerance_deg then
            last_stopped.failure = previous_stop_failure
        end
    elseif armed and approved and allowed and not REPORT_ONLY and not wrote_last_update and
           (left_servo.failure or right_servo.failure) then
        local left_consistent = left_servo:sample_unchanged()
        local right_consistent = right_servo:sample_unchanged()
        consistent = left_consistent and right_consistent
        -- Recovery is decided before this reread. A disputed report
        -- cannot complete recovery and release the opposite-side veto.
        if not left_consistent and previous_left then
            left_servo.failure = previous_left
        end
        if not right_consistent and previous_right then
            right_servo.failure = previous_right
        end
    end
    -- The firmware counts main loops, not milliseconds. Before switching
    -- sides, observe the previous output above stop after two timeouts.
    if last_stopped and not wrote_last_update and
       (start_ms - last_stopped.last_write_ms):tofloat() >= 2 * OVERRIDE_MS then
        local pwm = SRV_Channels:get_output_pwm_chan(last_stopped.motor)
        if pwm and pwm > required.Q_M_PWM_MIN then
            last_stopped = nil
        end
    end
    local now_ms = millis()
    -- Two short delays can add up to a missed renewal. Discard the
    -- callback's diagnoses just as for a single long delay.
    local overrun = (now_ms - start_ms):tofloat() > MAX_GAP_MS or
                    (wrote_last_update and last_stopped and
                     (now_ms - last_stopped.last_write_ms):tofloat() >= OVERRIDE_MS)
    local stop = nil
    if not armed then
        check_prearm(reason, now_ms, overrun)
    elseif reason and approved then
        approved = false
        gcs:send_text(ERROR, reason)
    elseif approved and allowed and not REPORT_ONLY and not overrun and consistent then
        stop = servo_to_stop(now_ms)
    end

    if overrun then
        -- Discard diagnoses made using inputs read across a scheduling gap.
        left_servo.failure, right_servo.failure = previous_left, previous_right
        reset(true)
    elseif stop and (not last_stopped or stop == last_stopped) then
        stop:apply_stop(now_ms)
    else
        -- Withhold renewal to release. A zero timeout would still write PWM.
        wrote_last_update = false
    end
    -- Commissioning uses SCHK, so log only the states kept after timing checks.
    left_servo:log()
    right_servo:log()
    left_servo:report(previous_left)
    right_servo:report(previous_right)
    return update, PERIOD_MS
end

return update, PERIOD_MS
