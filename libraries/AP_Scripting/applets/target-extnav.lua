--[[
  Locate this vehicle from a target whose global position is known.

  TARGET_ABSOLUTE gives the target's global position (e.g. from GNSS on a
  landing pad). TARGET_RELATIVE, from a sensor on this vehicle, gives the
  target's position relative to the vehicle. A TARGET_RELATIVE is paired with
  the latest TARGET_ABSOLUTE carrying the same id, and this vehicle's position
  (the target's position minus the relative position) is sent to the EKF as
  ExternalNav data through the visual odometry library.

  TARGET_ABSOLUTE ids are only unique within each sender, so TGTN_ABS_SYSID
  and TGTN_ABS_COMPID say which sender's ids correspond to TARGET_RELATIVE ids.
  If several senders have a target with a TARGET_RELATIVE's id, that
  TARGET_RELATIVE is not used.

  If both messages give the target's orientation (q_target), the difference
  between its reported and observed yaw corrects this vehicle's yaw, which is
  sent with the position so that ExternalNav can be the EKF's yaw source.
  Rotations the sender made into NED (q_sensor, or a LOCAL_NED frame) are
  assumed to use this vehicle's attitude, as reported by the autopilot.
--]]

local mavlink_msgs = require("MAVLink/mavlink_msgs")

local MAV_SEVERITY = {EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7}
local MSGID_TARGET_ABSOLUTE = 510
local MSGID_TARGET_RELATIVE = 511
local msg_map = {
    [MSGID_TARGET_ABSOLUTE] = "TARGET_ABSOLUTE",
    [MSGID_TARGET_RELATIVE] = "TARGET_RELATIVE",
}
local MAV_FRAME = {GLOBAL=0, GLOBAL_RELATIVE_ALT=3, LOCAL_NED=1, LOCAL_OFFSET_NED=7, BODY_FRD=12, GLOBAL_TERRAIN_ALT=10}
local ALT_FRAME = {ABSOLUTE=0, ABOVE_HOME=1, ABOVE_TERRAIN=3}
-- TARGET_ABSOLUTE.frame to Location altitude frame
local abs_alt_frame = {
    [MAV_FRAME.GLOBAL] = ALT_FRAME.ABSOLUTE,
    [MAV_FRAME.GLOBAL_RELATIVE_ALT] = ALT_FRAME.ABOVE_HOME,
    [MAV_FRAME.GLOBAL_TERRAIN_ALT] = ALT_FRAME.ABOVE_TERRAIN,
}
local INT32_MAX = 2147483647

local PARAM_TABLE_KEY = 98
local PARAM_TABLE_PREFIX = "TGTN_"
assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 4), 'could not add param table')

local function bind_add_param(name, idx, default_value)
    assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_value), string.format('could not add param %s', PARAM_TABLE_PREFIX .. name))
    return Parameter(PARAM_TABLE_PREFIX .. name)
end

--[[
  // @Param: TGTN_ENABLE
  // @DisplayName: Target ExternalNav enable
  // @Description: Enable sending this vehicle's position, derived from TARGET_ABSOLUTE and TARGET_RELATIVE, to the EKF as ExternalNav data. Requires VISO_TYPE=1 and an EKF origin
  // @Values: 0:Disabled,1:Enabled
  // @User: Standard
--]]
local TGTN_ENABLE = bind_add_param("ENABLE", 1, 1)

--[[
  // @Param: TGTN_ABS_AGE
  // @DisplayName: Target ExternalNav TARGET_ABSOLUTE maximum age
  // @Description: A TARGET_RELATIVE is only used if the matching TARGET_ABSOLUTE arrived within this time of it. If TARGET_ABSOLUTE gives the target's velocity, the target's position is moved forward to the time of the TARGET_RELATIVE
  // @Units: s
  // @Range: 0.1 10
  // @User: Standard
--]]
local TGTN_ABS_AGE = bind_add_param("ABS_AGE", 2, 2)

--[[
  // @Param: TGTN_ABS_SYSID
  // @DisplayName: Target ExternalNav TARGET_ABSOLUTE system id
  // @Description: MAVLink system id of the TARGET_ABSOLUTE sender whose target ids correspond to TARGET_RELATIVE ids. 0 accepts any sender
  // @Range: 0 255
  // @User: Standard
--]]
local TGTN_ABS_SYSID = bind_add_param("ABS_SYSID", 3, 0)

--[[
  // @Param: TGTN_ABS_COMPID
  // @DisplayName: Target ExternalNav TARGET_ABSOLUTE component id
  // @Description: MAVLink component id of the TARGET_ABSOLUTE sender whose target ids correspond to TARGET_RELATIVE ids. 0 accepts any component
  // @Range: 0 255
  // @User: Standard
--]]
local TGTN_ABS_COMPID = bind_add_param("ABS_COMPID", 4, 0)

mavlink:init(10, 2)
mavlink:register_rx_msgid(MSGID_TARGET_ABSOLUTE)
mavlink:register_rx_msgid(MSGID_TARGET_RELATIVE)

-- latest TARGET_ABSOLUTE for each sender and id
local targets = {}
local warned_no_origin = false
local warned_ambiguous = false

local function is_finite(v)
    return v == v and v ~= math.huge and v ~= -math.huge
end

-- unknown (NaN) uncertainties contribute nothing; VISO_POS_M_NSE is the floor
local function sq_or_zero(v)
    if is_finite(v) then
        return v * v
    end
    return 0
end

-- returns a normalised Quaternion from a (w, x, y, z) array, or nil if it is unknown ([0, 0, 0, 0])
local function quaternion_or_nil(a)
    if not (is_finite(a[1]) and is_finite(a[2]) and is_finite(a[3]) and is_finite(a[4])) then
        return nil
    end
    if a[1] == 0 and a[2] == 0 and a[3] == 0 and a[4] == 0 then
        return nil
    end
    local q = Quaternion()
    q:q1(a[1])
    q:q2(a[2])
    q:q3(a[3])
    q:q4(a[4])
    q:normalize()
    return q
end

local function wrap_pi(angle)
    return (angle + math.pi) % (2 * math.pi) - math.pi
end

-- fields that are not measured carry their invalid values
local function handle_target_absolute(msg, time_ms)
    if msg.lat == INT32_MAX or msg.lon == INT32_MAX or not is_finite(msg.alt) then
        return
    end
    local alt_frame = abs_alt_frame[msg.frame]
    if alt_frame == nil then
        return
    end
    local loc = Location()
    loc:lat(msg.lat)
    loc:lng(msg.lon)
    loc:set_alt_m(msg.alt, alt_frame)
    -- get_distance_NED() ignores altitude frames, so work in AMSL
    if not loc:change_alt_frame(ALT_FRAME.ABSOLUTE) then
        -- e.g. no home, or no terrain data at the target
        return
    end
    local vel = nil
    if is_finite(msg.vel[1]) and is_finite(msg.vel[2]) and is_finite(msg.vel[3]) then
        vel = Vector3f()
        vel:x(msg.vel[1])
        vel:y(msg.vel[2])
        vel:z(msg.vel[3])
    end
    -- ids are only unique within a sender
    targets[string.format("%u:%u:%u", msg.sysid, msg.compid, msg.id)] = {
        sysid = msg.sysid,
        compid = msg.compid,
        id = msg.id,
        time_ms = time_ms,
        loc = loc,
        vel = vel,
        pos_var = sq_or_zero(msg.position_std[1]),
        -- target body (FRD) to NED, or nil if unknown
        att = quaternion_or_nil(msg.q_target),
    }
end

-- returns the rotation from a TARGET_RELATIVE's observation frame to
-- vehicle-carried NED, or nil if the frame is not supported
local function observation_to_NED(msg, attitude)
    local q_sensor = quaternion_or_nil(msg.q_sensor)
    if q_sensor ~= nil then
        -- the fields are in the sensor frame
        return q_sensor
    end
    if msg.frame == MAV_FRAME.LOCAL_NED or msg.frame == MAV_FRAME.LOCAL_OFFSET_NED then
        return Quaternion()  -- identity
    end
    if msg.frame == MAV_FRAME.BODY_FRD then
        return attitude
    end
    return nil
end

-- returns the TARGET_ABSOLUTE that corresponds to a TARGET_RELATIVE id, or nil
local function find_target(id, time_ms)
    local sysid = TGTN_ABS_SYSID:get()
    local compid = TGTN_ABS_COMPID:get()
    local max_age_ms = TGTN_ABS_AGE:get() * 1000
    local found = nil
    for _, target in pairs(targets) do
        if target.id == id and
           (sysid == 0 or target.sysid == sysid) and
           (compid == 0 or target.compid == compid) and
           math.abs(time_ms - target.time_ms) <= max_age_ms then
            if found ~= nil then
                if not warned_ambiguous then
                    gcs:send_text(MAV_SEVERITY.WARNING, string.format("target-extnav: id %u from several senders; set TGTN_ABS_SYSID", id))
                    warned_ambiguous = true
                end
                return nil
            end
            found = target
        end
    end
    return found
end

local function handle_target_relative(msg, time_ms)
    local target = find_target(msg.id, time_ms)
    if target == nil then
        return
    end
    local age_s = (time_ms - target.time_ms) * 0.001
    if not (is_finite(msg.x) and is_finite(msg.y) and is_finite(msg.z)) then
        return
    end
    local origin = ahrs:get_origin()
    if origin == nil then
        if not warned_no_origin then
            gcs:send_text(MAV_SEVERITY.WARNING, "target-extnav: no EKF origin")
            warned_no_origin = true
        end
        return
    end
    local attitude = ahrs:get_quaternion()
    if attitude == nil then
        return
    end
    local obs_to_ned = observation_to_NED(msg, attitude)
    if obs_to_ned == nil then
        return
    end

    -- with no orientation for the target this gives no independent
    -- attitude, so the attitude error is set to its maximum
    local att_err = 1.5
    local yaw_correction = nil
    local q_observed = quaternion_or_nil(msg.q_target)
    if target.att ~= nil and q_observed ~= nil then
        -- the target's orientation in NED as observed, using this vehicle's attitude
        local observed = obs_to_ned * q_observed
        -- this vehicle's yaw is out by as much as the target's observed yaw
        yaw_correction = wrap_pi(target.att:get_euler_yaw() - observed:get_euler_yaw())
        local corrected = Quaternion()
        corrected:from_euler(attitude:get_euler_roll(), attitude:get_euler_pitch(), attitude:get_euler_yaw() + yaw_correction)
        attitude = corrected
        -- VISO_YAW_M_NSE is the floor
        att_err = math.sqrt(sq_or_zero(msg.yaw_std))
    end

    -- target position relative to the vehicle, in NED
    local rel_ned = Vector3f()
    rel_ned:x(msg.x)
    rel_ned:y(msg.y)
    rel_ned:z(msg.z)
    -- despite its name, earth_to_body() rotates by the quaternion (observation frame to NED here)
    obs_to_ned:earth_to_body(rel_ned)
    if yaw_correction ~= nil then
        -- the rotation into NED used the uncorrected yaw
        local q_yaw = Quaternion()
        q_yaw:from_euler(0, 0, yaw_correction)
        q_yaw:earth_to_body(rel_ned)
    end

    -- target position relative to the EKF origin at the time of the TARGET_RELATIVE
    local target_ned = origin:get_distance_NED(target.loc)
    if target.vel ~= nil then
        target_ned = target_ned + target.vel:scale(age_s)
    end
    local pos = target_ned - rel_ned

    local rel_var = sq_or_zero(msg.position_std[1]) + sq_or_zero(msg.position_std[2]) + sq_or_zero(msg.position_std[3])
    local pos_err = math.sqrt(target.pos_var + rel_var)

    visual_odom:handle_pose_estimate(time_ms, pos:x(), pos:y(), pos:z(), attitude, pos_err, att_err, 0, 0)
end

local function update()
    if TGTN_ENABLE:get() <= 0 then
        return update, 1000
    end
    -- one message per run keeps each run within SCR_VM_I_COUNT; decoding checks the CRC in Lua
    local raw, _, receive_timestamp = mavlink:receive_chan()
    if raw == nil then
        return update, 20
    end
    local msg = mavlink_msgs.decode(raw, msg_map)
    if msg ~= nil then
        local time_ms = receive_timestamp:toint()
        if msg.msgid == MSGID_TARGET_ABSOLUTE then
            handle_target_absolute(msg, time_ms)
        elseif msg.msgid == MSGID_TARGET_RELATIVE then
            handle_target_relative(msg, time_ms)
        end
    end
    return update, 1
end

gcs:send_text(MAV_SEVERITY.INFO, "target-extnav script loaded")

return update()
