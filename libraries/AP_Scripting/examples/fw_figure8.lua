--[[
   fly a rotating figure 8 around a ground target in GUIDED mode, for
   fixed wing aircraft and quadplanes in forward flight

   This is intended for camera gimbal calibration. The figure gives views
   of the target with both turn directions, a wide range of look
   directions and all headings. Pointing the camera at the target (ROI)
   is not handled by this script.

   The figure is two circles which touch at the crossing point. The
   inner lobe has a radius of WP_LOITER_RAD and encloses the target.
   The outer lobe is 0.65 of that radius and is flown in the opposite
   direction. The crossing point is 0.2 of WP_LOITER_RAD from the
   target, which is the closest the path comes to the target, so the
   aircraft passes close to the target but not over it.

   The aircraft joins on the inner lobe and flies to the first crossing.
   Each lap from there is an outer lobe followed by an inner lobe.
   Three laps rotate the figure a full turn in 120 degree steps, giving
   seven close passes including the first and last on the same side. It
   only rotates while the aircraft is on the inner lobe, so the outer
   lobe is a true circle over the ground. FIG8_COUNT is the number of
   complete patterns to fly, after which the aircraft returns to a
   normal GUIDED loiter around the target.

   The sign of WP_LOITER_RAD gives the direction of the inner lobe and
   of the rotation of the figure, positive is clockwise.

   start with MAV_CMD_WAYPOINT_USER_1 (31000) using COMMAND_INT only
   the command gets no reply if sent as COMMAND_LONG
   x and y give latitude and longitude in degrees times 1e7
   z gives altitude in metres in one of these frames or its _INT form
   - MAV_FRAME_GLOBAL_RELATIVE_ALT above home
   - MAV_FRAME_GLOBAL AMSL
   - MAV_FRAME_GLOBAL_TERRAIN_ALT above terrain

   a new target changes the mode to GUIDED
   x, y and z all zero reuse the current guided target, altitude and
   frame, and are only accepted when already in GUIDED

   Parameters are read when the figure is started.
   MAV_CMD_GUIDED_CHANGE_ALTITUDE overrides the guided target's
   altitude without stopping the figure.

   The script uses the normal descent slope and commands bank using
   MAV_CMD_GUIDED_CHANGE_HEADING. Changing the guided target's
   position, altitude or altitude frame stops the figure, as does
   a mode change, fence breach or disarming. Repeating the same target with
   MAV_CMD_DO_REPOSITION or changing only the loiter radius does not.

   The bank command has no timeout in the vehicle. If scripting is
   stopped or restarted while a figure is being flown the aircraft
   continues to track the last commanded heading. Change mode or send
   MAV_CMD_DO_REPOSITION to clear the heading override.

   command handling limitations
   - a queued figure command with a target can override a later mode
     change, including RTL
   - with MAV_OPTIONS bit 0 set, signed parameter reads and float rounding
     can cause incorrect filtering of extended system IDs
   - the MAVLink receive queue is shared, so scripts can discard each
     other's messages

   The path is tracked over the ground using the same method as the L1
   controller loiter, with NAVL1_PERIOD and NAVL1_DAMPING, so wind is
   handled without relying on the wind estimate. The wind estimate is
   only used to make the figure larger if ROLL_LIMIT_DEG would not hold
   the radius when flying downwind.
--]]

local mavlink_msgs = require("MAVLink/mavlink_msgs")

local MAV_SEVERITY = {EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7}
local MAV_RESULT = {ACCEPTED=0, TEMPORARILY_REJECTED=1, DENIED=2, UNSUPPORTED=3, FAILED=4, COMMAND_UNSUPPORTED_MAV_FRAME=9}
local MAV_COMP_ID_AUTOPILOT1 = 1
local GLOBAL_FRAMES = {
    [0] = true, [5] = true,   -- AMSL
    [3] = true, [6] = true,   -- above home
    [10] = true, [11] = true, -- above terrain
}
local HEADING_TYPE = {COURSE_OVER_GROUND=0, HEADING=1, DEFAULT=2}

local MAV_CMD_WAYPOINT_USER_1 = 31000
local MAV_CMD_DO_REPOSITION = 192
local MAV_DO_REPOSITION_FLAGS_CHANGE_MODE = 1
local MAV_CMD_GUIDED_CHANGE_HEADING = 43002

local MODE_GUIDED = 15

local RX_QUEUE_SIZE = 5
local POLL_MS = 10

local UPDATE_MS = 50
local GRAVITY_MSS = 9.80665

-- radial error integrator time constant in L1 periods, and limit as a proportion
local XTRACK_I_TIME = 1
local XTRACK_I_MAX = 0.5

-- shape of the figure as a proportion of the inner lobe radius
local OUTER_RADIUS_RATIO = 0.65
local OFFSET_RATIO = 0.2

-- laps in a complete pattern, the figure rotates by a full turn over these
local PATTERN_LAPS = 3

local PARAM_TABLE_KEY = 97
local PARAM_TABLE_PREFIX = "FIG8_"

-- add a parameter and bind it to a variable
local function bind_add_param(name, idx, default_value)
    assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_value), string.format('could not add param %s', name))
    return Parameter(PARAM_TABLE_PREFIX .. name)
end

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 5), 'could not add param table')

--[[
  // @Param: FIG8_ENABLE
  // @DisplayName: Figure 8 enable
  // @Description: Enable the figure 8 command
  // @Values: 0:Disabled,1:Enabled
  // @User: Standard
--]]
local FIG8_ENABLE = bind_add_param('ENABLE', 1, 0)

--[[
  // @Param: FIG8_COUNT
  // @DisplayName: Figure 8 pattern count
  // @Description: After joining on the inner lobe, fly this many patterns of three laps each. Each lap starts at the crossing and flies the outer then inner lobe, rotating the figure by 120 degrees. The aircraft then loiters around the target in GUIDED. Zero repeats until stopped.
  // @Range: 0 20
  // @Increment: 1
  // @User: Standard
--]]
local FIG8_COUNT = bind_add_param('COUNT', 2, 1)

local WP_LOITER_RAD = Parameter('WP_LOITER_RAD')
local NAVL1_PERIOD = Parameter('NAVL1_PERIOD')
local NAVL1_DAMPING = Parameter('NAVL1_DAMPING')
local ROLL_LIMIT_DEG = Parameter('ROLL_LIMIT_DEG')
local AIRSPEED_CRUISE = Parameter('AIRSPEED_CRUISE')
local RLL2SRV_TCONST = Parameter('RLL2SRV_TCONST')
local RLL2SRV_RMAX = Parameter('RLL2SRV_RMAX')
-- not available in all builds
local GUIDED_P = Parameter()
if not GUIDED_P:init('GUIDED_P') then
    GUIDED_P = nil
end

local COMMAND_INT_ID = mavlink_msgs.get_msgid("COMMAND_INT")
local msg_map = { [COMMAND_INT_ID] = "COMMAND_INT" }

-- take the command from the main firmware, only done once enabled
local registered = false
local function register_command()
    mavlink:init(RX_QUEUE_SIZE, 1)
    if not mavlink:register_rx_msgid(COMMAND_INT_ID) then
        -- registration can survive a scripting restart
        gcs:send_text(MAV_SEVERITY.INFO, "FIG8: reusing MAVLink registration")
    end
    assert(mavlink:block_command(MAV_CMD_WAYPOINT_USER_1), "cannot block command")
    registered = true
    gcs:send_text(MAV_SEVERITY.INFO, "FIG8: ready")
end

-- state of the figure, set up by start()
local fig = { active = false }

local function wrap_PI(angle)
    return (angle + math.pi) % (2 * math.pi) - math.pi
end

local function constrain(v, vmin, vmax)
    return math.max(math.min(v, vmax), vmin)
end

local function same_location(loc1, loc2)
    return loc1:lat() == loc2:lat() and loc1:lng() == loc2:lng() and
        loc1:alt() == loc2:alt() and loc1:get_alt_frame() == loc2:get_alt_frame()
end

--[[
  lateral acceleration to track a circle, based on AP_L1_Control::update_loiter()
  with positions in metres north and east
  returns the acceleration, positive to the right, and the distance outside the circle
--]]
local function l1_loiter(px, py, vx, vy, cx, cy, radius, direction)
    local period = math.max(NAVL1_PERIOD:get() or 17, 1)
    local damping = NAVL1_DAMPING:get() or 0.75

    -- gains for PD loop used when tracking the circle
    local omega = 2 * math.pi / period
    local Kx = omega * omega
    local Kv = 2 * damping * omega

    -- L1 gain used when capturing the circle
    local K_L1 = 4 * damping * damping

    local speed = math.sqrt(vx * vx + vy * vy)
    local groundspeed = math.max(speed, 1)
    local L1_dist = damping * period * groundspeed / math.pi

    -- unit vector from the centre to the aircraft
    local ax = px - cx
    local ay = py - cy
    local dist = math.sqrt(ax * ax + ay * ay)
    local ux, uy
    if dist > 0.1 then
        ux = ax / dist
        uy = ay / dist
    elseif speed > 0.1 then
        ux = vx / speed
        uy = vy / speed
    else
        local yaw = ahrs:get_yaw_rad()
        ux = math.cos(yaw)
        uy = math.sin(yaw)
    end

    -- velocity across and along the line to the centre
    local xtrackVelCap = ux * vy - uy * vx
    local ltrackVelCap = -(vx * ux + vy * uy)
    local Nu = math.atan(xtrackVelCap, ltrackVelCap)

    -- keep the previous turn decision when flying directly away from the centre
    local Nu_limit = 0.9 * math.pi
    if math.abs(Nu) > Nu_limit and math.abs(fig.last_Nu) > Nu_limit and Nu * fig.last_Nu < 0 then
        Nu = fig.last_Nu
    end
    fig.last_Nu = Nu

    Nu = constrain(Nu, -math.pi / 2, math.pi / 2)
    local latAccDemCap = K_L1 * groundspeed * groundspeed / L1_dist * math.sin(Nu)

    -- radial position and velocity errors
    local xtrackVelCirc = -ltrackVelCap
    local xtrackErrCirc = dist - radius
    local latAccDemCircPD = xtrackErrCirc * Kx + xtrackVelCirc * Kv

    -- don't let the PD term turn the wrong way when flying the wrong way round
    local velTangent = xtrackVelCap * direction
    local latAccDemCircCtr = velTangent * velTangent / math.max(0.5 * radius, radius + xtrackErrCirc)

    -- or when flying out from inside the circle
    if ltrackVelCap < 0 then
        if velTangent < 0 then
            latAccDemCircPD = math.max(latAccDemCircPD, 0)
        elseif xtrackErrCirc < 0 then
            latAccDemCircPD = math.max(latAccDemCircPD, -latAccDemCircCtr)
        end
    end
    local latAccDemCirc = direction * (latAccDemCircPD + latAccDemCircCtr)

    -- use the capture demand when outside the circle and it is the smaller turn
    if xtrackErrCirc > 0 and direction * latAccDemCap < direction * latAccDemCirc then
        return latAccDemCap, xtrackErrCirc
    end
    return latAccDemCirc, xtrackErrCirc
end

-- command a bank angle, positive to the right. Returns false on failure
local function set_bank(bank_rad)
    --[[
      the guided heading controller limits the bank angle to that given
      by the acceleration limit, so a large heading error gives the bank
      angle we want
    --]]
    local accel = GRAVITY_MSS * math.tan(math.abs(bank_rad))
    local offset = math.rad(100)
    if bank_rad < 0 then
        offset = -offset
    end
    local heading_deg = math.deg(ahrs:get_yaw_rad() + offset) % 360
    -- 360 is not accepted, allow for rounding to a float
    if heading_deg > 359.999 then
        heading_deg = 0
    end
    -- a course over ground command would restart the guided altitude slope
    return gcs:run_command_int(MAV_CMD_GUIDED_CHANGE_HEADING, { p1 = HEADING_TYPE.HEADING,
                                                              p2 = heading_deg,
                                                              p3 = accel }) == MAV_RESULT.ACCEPTED
end

-- true for a quadplane in VTOL flight, where the bank commands are not used
local function in_vtol_flight()
    return quadplane and quadplane:in_vtol_mode()
end

-- stop flying the figure
local function stop(reason)
    if not fig.active then
        return
    end
    fig.active = false
    if vehicle:get_mode() == MODE_GUIDED then
        -- return roll control to the guided mode navigation
        gcs:run_command_int(MAV_CMD_GUIDED_CHANGE_HEADING, { p1 = HEADING_TYPE.DEFAULT })
    end
    gcs:send_text(MAV_SEVERITY.INFO, string.format("FIG8: stopped, %s", reason))
end

-- start flying the figure around the target of a command
local function start(msg)
    if not GLOBAL_FRAMES[msg.frame] then
        return MAV_RESULT.COMMAND_UNSUPPORTED_MAV_FRAME
    end
    if FIG8_ENABLE:get() ~= 1 then
        return MAV_RESULT.DENIED
    end
    if not arming:is_armed() or not vehicle:get_likely_flying() then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: not flying")
        return MAV_RESULT.TEMPORARILY_REJECTED
    end
    if in_vtol_flight() then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: in VTOL flight")
        return MAV_RESULT.TEMPORARILY_REJECTED
    end
    if fence and fence:get_breaches() ~= 0 then
        -- leave the fence action in control
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: fence breached")
        return MAV_RESULT.TEMPORARILY_REJECTED
    end
    if quadplane and (param:get('Q_ENABLE') or 0) > 0 and (param:get('Q_GUIDED_MODE') or 0) ~= 0 then
        -- the aircraft would change to VTOL flight at the target
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: Q_GUIDED_MODE must be 0")
        return MAV_RESULT.DENIED
    end
    local use_guided_target = msg.x == 0 and msg.y == 0 and msg.z == 0
    if use_guided_target and vehicle:get_mode() ~= MODE_GUIDED then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: no guided target")
        return MAV_RESULT.DENIED
    end
    local count = FIG8_COUNT:get()
    if count < 0 or count > 20 or count ~= math.floor(count) then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: bad FIG8_COUNT")
        return MAV_RESULT.DENIED
    end
    local bank_max = constrain(ROLL_LIMIT_DEG:get() or 45, 5, 80)
    local guided_P = GUIDED_P and GUIDED_P:get()
    if not guided_P then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: GUIDED_P unavailable")
        return MAV_RESULT.UNSUPPORTED
    end
    if guided_P * math.rad(100) < bank_max * 100 then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: GUIDED_P too small")
        return MAV_RESULT.FAILED
    end

    local loiter_rad = WP_LOITER_RAD:get()
    local current_loc = ahrs:get_location()
    if not loiter_rad or not current_loc then
        return MAV_RESULT.TEMPORARILY_REJECTED
    end

    local direction = 1
    if loiter_rad < 0 then
        direction = -1
    end
    local radius1 = math.abs(loiter_rad)
    if radius1 < 1 then
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: bad radius")
        return MAV_RESULT.DENIED
    end

    -- true airspeed, allowing for flying faster than cruise
    local airspeed = math.max(AIRSPEED_CRUISE:get() or 20, ahrs:airspeed_EAS() or 0, 5)
    airspeed = airspeed * math.max(ahrs:get_EAS2TAS(), 1)

    -- make the figure large enough to hold the outer lobe downwind with 60% of the bank limit acceleration
    local max_speed = airspeed
    local wind = ahrs:get_wind()
    if wind then
        max_speed = max_speed + wind:xy():length()
    end
    local min_radius = max_speed * max_speed / (0.6 * GRAVITY_MSS * math.tan(math.rad(bank_max)))
    if radius1 * OUTER_RADIUS_RATIO < min_radius then
        radius1 = min_radius / OUTER_RADIUS_RATIO
        gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: radius increased for bank limit")
    end
    local radius2 = radius1 * OUTER_RADIUS_RATIO
    local offset = radius1 * OFFSET_RATIO

    if not use_guided_target then
        -- set the target as a GCS would, so the same checks apply
        local result = gcs:run_command_int(MAV_CMD_DO_REPOSITION, { p2 = MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
                                                                    x = msg.x, y = msg.y, z = msg.z,
                                                                    frame = msg.frame })
        if result ~= MAV_RESULT.ACCEPTED then
            gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: target rejected")
            return result
        end
    end
    -- keep the target as held by the vehicle so we can tell when it is changed
    local guided_target = vehicle:get_target_location()
    if not guided_target or vehicle:get_mode() ~= MODE_GUIDED then
        return MAV_RESULT.FAILED
    end

    --[[
      start on the inner lobe, placed so we join it on the far side from
      the crossing point. The first pass of the crossing point is then
      from the lobe where any error is away from the target
    --]]
    local ofs_NE = guided_target:get_distance_NE(current_loc)
    local axis = ofs_NE:angle() - direction * math.pi / 2

    -- rotation of the figure per metre flown round the inner lobe
    local rot_gain = direction / (PATTERN_LAPS * radius1)

    -- switch lobes early to allow for the time taken to reverse the bank
    local rmax = RLL2SRV_RMAX:get() or 0
    if rmax <= 0 then
        rmax = 60
    end
    local nominal_bank = math.atan(airspeed * airspeed / (math.min(radius1, radius2) * GRAVITY_MSS))
    local lead_time = (RLL2SRV_TCONST:get() or 0.5) + math.min(nominal_bank, math.rad(bank_max)) / math.rad(rmax)

    fig = {
        active = true,
        guided_target = guided_target,
        direction = direction,
        radius = { radius1, radius2 },
        offset = offset,
        bank_max = math.rad(bank_max),
        axis = axis,
        rot_rate = 0,
        rot_gain = rot_gain,
        count = count * PATTERN_LAPS,
        lead_time = lead_time,
        lobe = 1,
        armed = false,
        joined = false,
        last_Nu = 0,
        xtrack_I = 0,
        last_ms = millis(),
        laps = 0,
    }

    gcs:send_text(MAV_SEVERITY.INFO, string.format("FIG8: started, radius %.0fm/%.0fm offset %.0fm", direction * radius1, radius2, offset))
    return MAV_RESULT.ACCEPTED
end

-- fly the figure
local function update_figure()
    if vehicle:get_mode() ~= MODE_GUIDED then
        stop("mode change")
        return
    end
    if in_vtol_flight() then
        stop("VTOL flight")
        return
    end
    if not arming:is_armed() then
        stop("disarmed")
        return
    end
    if fence and fence:get_breaches() ~= 0 then
        -- leave the fence action in control
        stop("fence breach")
        return
    end
    local guided_target = vehicle:get_target_location()
    if not guided_target or not same_location(guided_target, fig.guided_target) then
        stop("new guided target")
        return
    end
    local current_loc = ahrs:get_location()
    local vel = ahrs:groundspeed_vector()
    if not current_loc or not vel then
        stop("no position")
        return
    end

    local now_ms = millis()
    local dt = (now_ms - fig.last_ms):tofloat() * 0.001
    fig.last_ms = now_ms
    dt = constrain(dt, 0, 0.2)
    fig.axis = wrap_PI(fig.axis + fig.rot_rate * dt)

    -- position relative to the target
    local pos = fig.guided_target:get_distance_NE(current_loc)
    local px = pos:x()
    local py = pos:y()

    -- velocity relative to the rotating figure
    local vx = vel:x() + fig.rot_rate * py
    local vy = vel:y() - fig.rot_rate * px
    local speed = math.sqrt(vx * vx + vy * vy)

    -- rotate in step with progress round the inner lobe, hold the figure on the outer lobe
    local rot_rate = 0
    if fig.lobe == 1 and fig.joined then
        rot_rate = fig.rot_gain * speed
    end
    fig.rot_rate = fig.rot_rate + constrain(rot_rate - fig.rot_rate, -0.05 * dt, 0.05 * dt)

    --[[
      ux,uy is the unit vector from the target to the crossing point and
      tx,ty is the direction of travel at the crossing point
    --]]
    local ux = math.cos(fig.axis)
    local uy = math.sin(fig.axis)
    local tx = -uy * fig.direction
    local ty = ux * fig.direction

    -- distance along the direction of travel from the crossing point
    local xx = fig.offset * ux
    local xy = fig.offset * uy
    local along = (px - xx) * tx + (py - xy) * ty
    -- limit the lead to 30 degrees on the lobe
    local lead = math.min(fig.lead_time * speed, 0.5 * fig.radius[fig.lobe])

    -- centre distance from the target along the axis, and direction of this lobe
    local function lobe_centre(lobe)
        if lobe == 1 then
            return fig.offset - fig.radius[1], fig.direction
        end
        return fig.offset + fig.radius[2], -fig.direction
    end

    local centre_dist, direction = lobe_centre(fig.lobe)
    -- distance from the centre along the axis, the crossing point side is positive
    local axis_dist = (px * ux + py * uy - centre_dist) * (fig.offset - centre_dist)

    if not fig.joined then
        -- hold the figure still until we are first on the path
        local cdist = math.sqrt((px - centre_dist * ux) ^ 2 + (py - centre_dist * uy) ^ 2)
        fig.joined = math.abs(cdist - fig.radius[fig.lobe]) < 0.2 * fig.radius[fig.lobe]
    elseif axis_dist < 0 then
        -- on the far side of the lobe from the crossing point
        if not fig.armed and fig.lobe == 1 and fig.laps == 0 then
            gcs:send_text(MAV_SEVERITY.INFO, "FIG8: approaching first crossing")
        end
        fig.armed = true
    elseif fig.armed and along > -lead then
        fig.armed = false
        if fig.lobe == 1 and fig.count > 0 and fig.laps >= fig.count then
            stop("complete")
            return
        end
        fig.lobe = 3 - fig.lobe
        if fig.lobe == 1 then
            fig.laps = fig.laps + 1
        end
        centre_dist, direction = lobe_centre(fig.lobe)
    end

    local radius = fig.radius[fig.lobe]
    local lat_accel, xtrack = l1_loiter(px, py, vx, vy, centre_dist * ux, centre_dist * uy, radius, direction)

    -- coriolis acceleration from the rotation of the figure
    lat_accel = lat_accel + 2 * fig.rot_rate * speed

    -- scale for the turn achieved for a bank angle, from the integrator
    lat_accel = lat_accel * (1 + fig.xtrack_I)

    -- same pitch compensation as AP_L1_Control::nav_roll_cd()
    local pitch = constrain(ahrs:get_pitch_rad(), -math.rad(60), math.rad(60))
    local bank = math.atan(lat_accel / (GRAVITY_MSS * math.cos(pitch)))

    --[[
      slow integrator to remove steady radial error, the L1 loiter does
      not have this. Only run when close to the path and not bank limited
    --]]
    if math.abs(bank) < fig.bank_max and math.abs(xtrack) < 0.2 * radius then
        local period = math.max(NAVL1_PERIOD:get() or 17, 1)
        local gain = (2 * math.pi / period) ^ 2 / (XTRACK_I_TIME * period)
        local centripetal = math.max((vx * vx + vy * vy) / radius, 0.5)
        fig.xtrack_I = constrain(fig.xtrack_I + xtrack * gain * dt / centripetal, -XTRACK_I_MAX, XTRACK_I_MAX)
    end
    bank = constrain(bank, -fig.bank_max, fig.bank_max)

    if not set_bank(bank) then
        stop("heading command failed")
        return
    end

    if logger then
        logger:write('FIG8', 'Lobe,Lap,Axis,XTrk,Bank,TDist,I', 'BHfffff', '--hmdm-', '-------',
                     fig.lobe, fig.laps, math.deg(fig.axis), xtrack, math.deg(bank), pos:length(), fig.xtrack_I)
    end
end

-- apply the same check of the sender as the vehicle does for commands
local function sender_allowed(sysid)
    if ((param:get('MAV_OPTIONS') or 0) & 1) == 0 or sysid == param:get('MAV_SYSID') then
        return true
    end
    local low = param:get('MAV_GCS_SYSID') or 255
    local high = param:get('MAV_GCS_SYSID_HI') or 0
    if high <= low then
        return sysid == low
    end
    return sysid >= low and sysid <= high
end

local retry_ack

-- handle one incoming command
local function handle_command(msg, chan)
    -- decode raises on a message id another script has registered
    local ok, parsed_msg = pcall(mavlink_msgs.decode, msg, msg_map)
    if not ok or not parsed_msg or parsed_msg.command ~= MAV_CMD_WAYPOINT_USER_1 then
        return
    end
    if parsed_msg.target_component ~= 0 and parsed_msg.target_component ~= MAV_COMP_ID_AUTOPILOT1 then
        return
    end
    if not sender_allowed(parsed_msg.sysid) then
        return
    end
    local ack = {
        command = parsed_msg.command,
        result = start(parsed_msg),
        progress = 0,
        result_param2 = 0,
        target_system = 0, -- send_chan supplies the full target
        target_component = parsed_msg.compid,
    }
    local msgid, payload = mavlink_msgs.encode("COMMAND_ACK", ack)
    if not mavlink:send_chan(chan, msgid, payload, parsed_msg.sysid) then
        retry_ack = { chan = chan, msgid = msgid, payload = payload, sysid = parsed_msg.sysid }
    end
end

local function update()
    if not registered then
        if FIG8_ENABLE:get() ~= 1 then
            return UPDATE_MS
        end
        register_command()
    end

    -- retry once if the transmit buffer was full, without repeating the command
    if retry_ack then
        if not mavlink:send_chan(retry_ack.chan, retry_ack.msgid, retry_ack.payload, retry_ack.sysid) then
            gcs:send_text(MAV_SEVERITY.WARNING, "FIG8: failed to send command ACK")
        end
        retry_ack = nil
    end

    -- drain bursts one message per callback for a fresh instruction budget
    local previous_fig = fig
    local msg, chan = mavlink:receive_chan()
    if msg then
        handle_command(msg, chan)
    end

    -- keep the bank updates at 20 Hz regardless of command traffic
    local delay_ms = msg and 1 or POLL_MS
    if fig.active then
        local remaining_ms = UPDATE_MS - (millis() - fig.last_ms):tofloat()
        if fig ~= previous_fig or remaining_ms <= 0 then
            update_figure()
        else
            delay_ms = math.min(delay_ms, remaining_ms)
        end
    end
    return delay_ms
end

-- an error must not leave the last bank command in place
local function protected_update()
    local success, result = pcall(update)
    if not success then
        gcs:send_text(MAV_SEVERITY.ERROR, "FIG8: " .. tostring(result))
        if not registered then
            -- retrying cannot free a slot in the shared registration table
            return
        end
        pcall(stop, "script error")
        return protected_update, 1000
    end
    return protected_update, result
end

gcs:send_text(MAV_SEVERITY.INFO, "FIG8: loaded")

return protected_update, UPDATE_MS
