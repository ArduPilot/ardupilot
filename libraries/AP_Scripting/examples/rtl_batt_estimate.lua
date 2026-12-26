-- quadplane landing battery estimate. Calculates the estimated battery if you start the landing sequence now, sent
-- as a BATT_LAND NAMED_VALUE_FLOAT battery percentage value. Sent every 4 seconds.
-- A value of -1 means disarmed or unavailable. Zero includes predicted exhaustion.
-- Assumes RTL_AUTOLAND 4 (return path), 2 (landing sequence) or 1 (via home).
-- Models a commanded RTL, not battery failsafe overrides, rally diversion,
-- QRTL or a go-around. Uses wind vector and terrain at waypoint centres.
-- Gives -1 for VTOL flight before the landing (Q_ENABLE 2, Q_GUIDED_MODE
-- loiters, a VTOL transition or no fixed-wing approach) and for a
-- fixed-wing spiral approach. Jump counters start fresh (not readable),
-- DO_SET_HOME gives -1, and a very short final leg flown entirely in VTOL
-- and the approach airspeed schedule are approximated by BLND_TRANS_S.
-- BLND log fields are the selected mission index, predicted mAh to land and %.

-- the values below are for an ARACE Phoenix with a MT11 camera and starlink-mini
-- Cruise fit around 19-23 m/s EAS. Positive climb adds power, descent saves
-- power down to the glide floor. All speeds in m/s, heights in metres.
local model = {
    reference_eas_mps = 20,     -- airspeed at which cruise_w was measured
    cruise_w = 605,             -- level flight at reference_eas_mps
    watts_per_mps = 50,         -- local slope with airspeed
    tas_scale = 1.06,           -- GPS minus wind / (EAS * EAS2TAS), 1.00 before rebuild
    climb_w_per_mps = 205,
    descent_w_per_mps = 185,
    glide_w = 90,
    climb_mps = 3.5,
    sink_mps = 3,
    loiter_exit_s = 12,         -- alignment after LOITER_TO_ALT
    hover_w = 2200,             -- average during VTOL descent
    transition_s = 6,           -- equivalent hover time for braking/settling
    pack_v_per_pct = 0.16,      -- average resting voltage drop per % used, 12S
    pack_min_v = 34,            -- bound the extrapolation near empty
    pack_ohms = 0.026,
}

local PARAM_TABLE_KEY = 184
assert(param:add_table(PARAM_TABLE_KEY, "BLND_", 4))
local function setting(index, name, default)
    assert(param:add_param(PARAM_TABLE_KEY, index, name, default))
    return Parameter("BLND_" .. name)
end
--[[
  // @Param: BLND_CRUISE_W
  // @DisplayName: Cruise power
  // @Description: Level flight power at the reference airspeed
  // @Units: W
  // @Range: 50 5000
  // @User: Advanced
--]]
local cruise_w = setting(1, "CRUISE_W", model.cruise_w)
--[[
  // @Param: BLND_HOVER_W
  // @DisplayName: Hover power
  // @Description: Average power during the VTOL descent
  // @Units: W
  // @Range: 100 20000
  // @User: Advanced
--]]
local hover_w = setting(2, "HOVER_W", model.hover_w)
--[[
  // @Param: BLND_TRANS_S
  // @DisplayName: Transition time
  // @Description: Equivalent hover time for braking and settling before the VTOL descent
  // @Units: s
  // @Range: 0 60
  // @User: Advanced
--]]
local transition_s = setting(3, "TRANS_S", model.transition_s)
--[[
  // @Param: BLND_TAS_SCALE
  // @DisplayName: TAS scale
  // @Description: Correction from EAS times EAS2TAS to true airspeed
  // @Range: 0.8 1.2
  // @User: Advanced
--]]
local tas_scale = setting(4, "TAS_SCALE", model.tas_scale)

local MAV_CMD_NAV_WAYPOINT = 16
local MAV_CMD_NAV_LOITER_TURNS = 18
local MAV_CMD_NAV_LOITER_TIME = 19
local MAV_CMD_NAV_LAND = 21
local MAV_CMD_NAV_LOITER_TO_ALT = 31
local MAV_CMD_NAV_VTOL_LAND = 85
local MAV_CMD_NAV_LAST = 95
local MAV_CMD_DO_JUMP = 177
local MAV_CMD_DO_CHANGE_SPEED = 178
local MAV_CMD_DO_RETURN_PATH_START = 188
local MAV_CMD_DO_LAND_START = 189
local MAV_CMD_DO_PARACHUTE = 208
local MAV_CMD_NAV_SET_YAW_SPEED = 213
local MAV_CMD_DO_JUMP_TAG = 601
local MAV_CMD_DO_VTOL_TRANSITION = 3000
local MAV_CMD_NAV_SCRIPT_TIME = 42702
local MAV_CMD_NAV_ATTITUDE_TIME = 42703

local MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
local MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6
local MAV_FRAME_GLOBAL_TERRAIN_ALT = 10
local MAV_FRAME_GLOBAL_TERRAIN_ALT_INT = 11
local SPEED_TYPE_AIRSPEED = 0
local MAV_VTOL_STATE_FW = 4
local NAV_VTOL_LAND_OPTIONS_FW_SPIRAL_APPROACH = 1

local ALT_FRAME_ABSOLUTE = 0
local RTL_THEN_DO_LAND_START = 1
local RTL_IMMEDIATE_DO_LAND_START = 2
local RTL_DO_RETURN_PATH_START = 4
local SWITCH_QRTL = 1
local VTOL_APPROACH_QRTL = 2
local QRTL_ALWAYS = 3
local Q_ENABLE_VTOL_AUTO = 2
local Q_OPTION_ALLOW_FW_LAND = 1 << 2
local Q_OPTION_MISSION_LAND_FW_APPROACH = 1 << 4
local Q_OPTION_DISABLE_APPROACH = 1 << 16
local LOITER_RADIUS_DEFAULT = 60
local MIS_OPTION_DONT_ZERO_COUNTER = 1 << 3

-- Plane 4.7 flies straight to the end of the nearest leg. From 4.8
-- Plane can first fly to a virtual waypoint on the leg, using its start index.
local JOIN_MID_LEG = FWVersion and (FWVersion:major() > 4 or FWVersion:minor() >= 8)

-- Near the ground the standard atmosphere gives about 5% more TAS per
-- 1000 m at constant EAS, since TAS/EAS varies as 1 / sqrt(air density).
local TAS_FRACTION_PER_M = 0.00005

-- AP_Mission::jump_to_closest_mission_leg shares a 1000-command search
-- limit across return paths. Give the selected route a fresh limit so
-- a jump loop cannot keep the estimator running indefinitely.
local MAX_ROUTE_STEPS = 1000
local STEPS_PER_CALLBACK = 8
local MAX_CONSECUTIVE_JUMPS = 64 -- AP_Mission::get_next_cmd limit
local MAV_CMD_DO_SET_HOME = 179

local abs, min, max, sqrt = math.abs, math.min, math.max, math.sqrt
local ground = {}
local s -- one snapshot, processed in small batches to bound Lua VM time
local started

-- Re-read the mission each cycle. Reject a result if the mission changed
-- between callbacks, even if the new mission has the same length. Older
-- firmware exposes only the count, so same-length edits can take one cycle.
local function mission_version()
    if mission.last_change_time_ms then
        return mission:last_change_time_ms():toint()
    end
    return mission:num_commands()
end

local function wind_estimate()
    if ahrs.get_wind then
        -- Assume calm air until the wind estimate is available.
        return ahrs:get_wind() or Vector3f()
    end
    -- Plane 4.7 has only the original binding.
    ---@diagnostic disable-next-line: deprecated
    return ahrs:wind_estimate()
end

-- Cache successful terrain lookups by waypoint and coordinates. The entire
-- route need not fit in AP_Terrain's RAM cache. Missing tiles load asynchronously.
local function point(i, item)
    local loc = Location()
    loc:lat(item:x())
    loc:lng(item:y())
    local frame, alt = item:frame(), item:z()
    if frame == MAV_FRAME_GLOBAL_RELATIVE_ALT or frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT then
        alt = alt + s.home_alt
    elseif frame == MAV_FRAME_GLOBAL_TERRAIN_ALT or frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT then
        local h = ground[i]
        if not h or h.lat ~= item:x() or h.lng ~= item:y() then
            if not terrain or not terrain:enabled() then
                return loc, nil
            end
            local height = terrain:height_amsl(loc, true)
            if height then
                h = {lat = item:x(), lng = item:y(), alt = height}
                ground[i] = h
            else
                s.missing = true
                s.wait = s.wait or millis()
                return loc, nil
            end
        end
        alt = alt + h.alt
    end
    s.wait = nil
    return loc, alt
end

-- Match Plane: zero lat/lng is the current position. A zero altitude is
-- the current altitude there, and for loiters in a relative frame.
local function nav_point(i, item, cmd)
    local here = item:x() == 0 and item:y() == 0
    if here and item:z() == 0 then
        return s.loc:copy(), s.alt
    end
    local frame = item:frame()
    local terrain_frame = frame == MAV_FRAME_GLOBAL_TERRAIN_ALT or frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT
    local relative = frame == MAV_FRAME_GLOBAL_RELATIVE_ALT or frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    if item:z() == 0 and relative
        and (cmd == MAV_CMD_NAV_LOITER_TURNS or cmd == MAV_CMD_NAV_LOITER_TIME
             or cmd == MAV_CMD_NAV_LOITER_TO_ALT) then
        local loc = point(i, item)
        return loc, s.alt
    end
    if item:z() == 0 and terrain_frame and cmd ~= MAV_CMD_NAV_WAYPOINT then
        return s.loc:copy(), nil -- current height above terrain is not modelled
    end
    if not here then
        return point(i, item)
    end
    if terrain_frame then
        return s.loc:copy(), nil
    end
    local _, alt = point(i, item)
    return s.loc:copy(), alt
end

-- Give missing terrain tiles time to load from disk, without using up
-- the route step budget.
local function retry(i)
    if not s.missing or not s.wait then
        return false
    end
    -- Bound the total wait too, so the battery snapshot stays fresh.
    if (millis() - s.wait):toint() < 2500 and (millis() - started):toint() < 5000 then
        s.index, s.budget, s.retrying = i, s.budget + 1, true
        return true
    end
    s.wait = nil -- give up on this tile, fresh wait for the next one
    return false
end

-- Match AP_Mission::calc_rejoin_loc for the straight legs modelled here.
local function rejoin_point(item, leg, fraction, alt)
    if not leg or fraction >= 1 or s.jumped or not s.prev_alt or not alt then
        return
    end
    if s.prev_z == 0 or item:z() == 0 or (item:x() == 0 and item:y() == 0) then
        return
    end
    local cmd = item:command()
    if cmd ~= MAV_CMD_NAV_WAYPOINT and cmd ~= MAV_CMD_NAV_LOITER_TURNS
        and cmd ~= MAV_CMD_NAV_LOITER_TIME and cmd ~= MAV_CMD_NAV_LOITER_TO_ALT then
        return
    end
    -- Approximate the height along a terrain leg by interpolating AMSL.
    local via = s.prev:copy()
    via:offset(fraction * leg:x(), fraction * leg:y())
    return {loc = via, alt = s.prev_alt + fraction * (alt - s.prev_alt)}
end

-- AP_Mission::distance_to_mission_leg projects in 3D, omitting the
-- vertical component of a vector if either altitude is unavailable.
local function score(i, item, loc, alt)
    local start = s.prev or loc
    local z = s.prev_alt
    if not s.prev then z = alt end
    local pos = start:get_distance_NE(s.loc)
    local n, e, u = pos:x(), pos:y(), z and s.alt - z or 0
    local leg, fraction
    if s.prev then
        leg = start:get_distance_NE(loc)
        local x, y, h = leg:x(), leg:y(), z and alt and alt - z or 0
        local length2 = x*x + y*y + h*h
        if length2 == 0 then
            if JOIN_MID_LEG then
                s.prev, s.prev_alt = loc, alt
                s.prev_index, s.prev_z, s.jumped = i, item:z(), false
            end
            return
        end
        fraction = max(0, min(1, (n*x + e*y + u*h) / length2))
        n, e, u = n - fraction*x, e - fraction*y, u - fraction*h
    end
    local d2 = n*n + e*e + u*u
    if not s.dist or d2 < s.dist or s.restart then
        s.restart = false
        s.dist = d2
        s.via = JOIN_MID_LEG and rejoin_point(item, leg, fraction, alt)
        s.candidate = s.via and s.prev_index or i
    end
    s.prev, s.prev_alt = loc, alt
    if JOIN_MID_LEG then
        s.prev_index, s.prev_z, s.jumped = i, item:z(), false
    end
end

-- Consume charge in mAh at approximate loaded voltage, allowing for the
-- falling pack voltage over a long return. Start with the live resting voltage.
local function consume(watts, seconds)
    local v = s.volts - model.pack_v_per_pct * s.used * 100 / s.capacity
    local loaded = max(model.pack_min_v, v - model.pack_ohms * watts / max(v, model.pack_min_v))
    s.used = s.used + watts * seconds / (3.6 * loaded)
end

local function set_speed(eas)
    s.eas = eas
    s.power = cruise_w:get() + (eas - model.reference_eas_mps) * model.watts_per_mps
    return eas > 0 and s.power > 0
end

local function fly(loc, alt, cmd, item)
    local ne = s.loc:get_distance_NE(loc)
    local n, e = ne:x(), ne:y()
    local distance = sqrt(n*n + e*e)
    -- Adjust the current AHRS conversion for the altitude of this leg.
    local tas = s.eas * s.eas2tas * (1 + TAS_FRACTION_PER_M * (s.alt - s.start_alt))
    local time = 0
    if distance > 1 then
        local along = (s.wn*n + s.we*e) / distance
        local cross = (s.wn*e - s.we*n) / distance
        if abs(cross) >= tas then return false end
        local gs = sqrt(tas*tas - cross*cross) + along
        if gs <= 0 then return false end
        time = distance / gs
    end

    -- MAV_CMD_NAV_VTOL_LAND holds the entry altitude until the vertical descent.
    local dz = cmd == MAV_CMD_NAV_VTOL_LAND and 0 or alt - s.alt
    local vertical = max(dz / model.climb_mps, -dz / model.sink_mps)
    if cmd == MAV_CMD_NAV_LOITER_TO_ALT then
        time = max(time, vertical) + model.loiter_exit_s
    elseif cmd == MAV_CMD_NAV_LOITER_TURNS then
        -- Plane uses its loiter radius, or a default, for radii up to 1 m.
        local radius = abs(item:param3())
        if radius <= 1 then
            radius = abs(param:get("WP_LOITER_RAD") or 0)
            if radius <= 1 then radius = LOITER_RADIUS_DEFAULT end
        end
        time = time + 2 * math.pi * radius * item:param1() / tas
    elseif cmd == MAV_CMD_NAV_LOITER_TIME then
        time = time + item:param1()
    end
    -- Carry unachieved altitude changes through short legs.
    dz = min(model.climb_mps * time, max(-model.sink_mps * time, dz))
    local extra = dz * (dz > 0 and model.climb_w_per_mps or model.descent_w_per_mps)
    if time > 0 then
        consume(max(model.glide_w, s.power + extra / time), time)
    end
    s.loc, s.alt = loc, s.alt + dz
    if cmd == MAV_CMD_NAV_VTOL_LAND then
        local height = max(0, s.alt - alt)
        local final = param:get("Q_LAND_FINAL_ALT")
        local down, slow = param:get("Q_WP_SPD_DN"), param:get("Q_LAND_FINAL_SPD")
        if not final or not down or not slow or down <= 0 or slow <= 0 then
            return false
        end
        -- QuadPlane blends the descent rate over 6 m above Q_LAND_FINAL_ALT.
        local blend = max(0, min(6, height - final))
        local top = slow + (down - slow) * blend / 6
        local t_blend = blend / slow
        if abs(top - slow) > 0.001 then
            t_blend = blend * math.log(top / slow) / (top - slow)
        end
        local settle = 0
        if not quadplane:in_vtol_land_descent() then
            settle = transition_s:get() + max(0, param:get("Q_RTL_PAUSE_TIME") or 0)
        end
        consume(hover_w:get(), settle + max(0, height - final - blend) / down + t_blend + min(height, final) / slow)
    end
    return true
end

local function begin()
    -- Don't queue terrain requests during Plane's pre-arm terrain checks.
    if not arming:is_armed() then
        ground = {}
        return
    end
    local mode = param:get("RTL_AUTOLAND")
    if mode ~= RTL_THEN_DO_LAND_START and mode ~= RTL_IMMEDIATE_DO_LAND_START and mode ~= RTL_DO_RETURN_PATH_START then
        return
    end
    -- These modes land with QRTL instead of following the mission.
    local q_rtl = param:get("Q_RTL_MODE")
    if q_rtl == QRTL_ALWAYS or q_rtl == VTOL_APPROACH_QRTL
        or (q_rtl == SWITCH_QRTL and mode == RTL_THEN_DO_LAND_START) then
        return
    end
    -- AUTO starts in VTOL mode.
    if param:get("Q_ENABLE") == Q_ENABLE_VTOL_AUTO then return end
    local loc = ahrs:get_location()
    if not loc or not ahrs:home_is_set() or not loc:change_alt_frame(ALT_FRAME_ABSOLUTE) then
        return
    end
    -- RTL entry switches to QRTL near home, low, with VTOL motors active.
    if q_rtl == SWITCH_QRTL and (quadplane:in_vtol_mode() or quadplane:in_assisted_flight()) then
        local radius = 1.5 * max(abs(param:get("WP_LOITER_RAD") or 0), abs(param:get("RTL_RADIUS") or 0))
        local q_alt = param:get("Q_RTL_ALT") or 0
        if loc:get_distance(ahrs:get_home()) < radius
            and loc:alt() * 0.01 - ahrs:get_home():alt() * 0.01 < q_alt then
            return
        end
    end
    if battery:num_instances() == 0 or not battery:healthy(0) then
        return
    end
    local capacity = battery:pack_capacity_mah(0) -- BATT_CAPACITY
    local pct = battery:capacity_remaining_pct(0)
    local mah = battery:consumed_mah(0)
    local volts = battery:voltage_resting_estimate(0)
    local eas = param:get("AIRSPEED_CRUISE")
    if capacity <= 0 or not pct or pct > 100 or volts <= 0 or not eas then
        return
    end
    -- Use sub-percent resolution when the monitor agrees with coulomb counting.
    local counted = mah and 100 * (1 - mah / capacity)
    if counted and abs(counted - pct) < 1 then
        pct = max(0, min(100, counted))
    end
    local wind, home = wind_estimate(), ahrs:get_home()
    local alt = loc:alt() * 0.01
    s = {
        capacity = capacity, pct = pct, volts = volts, used = 0,
        loc = loc, alt = alt, start_alt = alt, home_alt = home:alt() * 0.01,
        wn = wind:x(), we = wind:y(), cruise = eas, eas2tas = ahrs:get_EAS2TAS() * tas_scale:get(),
        marker = mode == RTL_DO_RETURN_PATH_START and MAV_CMD_DO_RETURN_PATH_START or MAV_CMD_DO_LAND_START,
        version = mission_version(), count = mission:num_commands(), scan = 1, budget = MAX_ROUTE_STEPS,
    }
    if not set_speed(eas) or s.eas2tas <= 0 or hover_w:get() <= 0 or transition_s:get() < 0 then
        s = nil
        return
    end
    if mode == RTL_THEN_DO_LAND_START then
        local rtl = param:get("RTL_ALTITUDE")
        if not rtl or not fly(home, rtl < 0 and alt or s.home_alt + rtl, MAV_CMD_NAV_LOITER_TO_ALT) then
            s = nil
        end
    end
end

local function follow(i)
    s.index, s.jumps, s.chain, s.restart = i, {}, 0, false
end

local function finish_path()
    if s.dist and (not s.best or s.dist <= s.best) then
        s.best, s.join, s.rejoin = s.dist, s.candidate, s.via
    end
    s.index = nil
end

-- Read the live mission each cycle. Searching a path and flying from the
-- winning index use independent jump counters (assume fresh DO_JUMPs).
local function step()
    if not s.index then
        if s.scan >= s.count or s.budget == 0 then
            if not s.join then return -1 end
            s.flying, s.budget = true, MAX_ROUTE_STEPS
            follow(s.join)
            if s.rejoin then
                if not fly(s.rejoin.loc, s.rejoin.alt, MAV_CMD_NAV_WAYPOINT) then
                    return -1
                end
                s.index = s.join + 1
                return
            end
        else
            local i = s.scan
            s.scan = i + 1
            local item = mission:get_item(i)
            if not item then return -1 end
            if item:command() == s.marker then
                s.marker_index, s.prev, s.dist = i, nil, nil
                follow(i)
            end
            return
        end
    end

    local i = s.index
    if i < 1 or i >= s.count or s.budget <= 0 then
        if s.flying then return -1 end
        -- Plane can select an unfinished return path, including one ended by
        -- an invalid jump. Following it gives -1 rather than another landing.
        if (i < 1 or i >= s.count) and s.marker == MAV_CMD_DO_RETURN_PATH_START then
            finish_path()
        else
            s.index = nil
        end
        return
    end
    local item = mission:get_item(i)
    if not item then return -1 end
    local cmd = item:command()
    s.index, s.budget = i + 1, s.budget - 1
    if cmd == MAV_CMD_DO_JUMP_TAG and mission.get_index_of_jump_tag then
        cmd = MAV_CMD_DO_JUMP
    end
    if cmd == MAV_CMD_DO_JUMP then
        s.chain = (s.chain or 0) + 1
        if s.chain > MAX_CONSECUTIVE_JUMPS then
            if s.flying then return -1 end
            if s.marker == MAV_CMD_DO_RETURN_PATH_START then
                finish_path()
            else
                s.index = nil
            end
            return
        end
        -- AP_Mission's search follows jumps without using its step limit.
        if not s.flying then s.budget = s.budget + 1 end
        local target = item:param1()
        if item:command() == MAV_CMD_DO_JUMP_TAG then
            target = mission:get_index_of_jump_tag(target)
        end
        local done, repeats = s.jumps[i] or 0, item:param2()
        if repeats == -1 or done < repeats then
            s.jumps[i], s.index = done + 1, target
        elseif ((param:get("MIS_OPTIONS") or 0) & MIS_OPTION_DONT_ZERO_COUNTER) == 0 then
            s.jumps[i] = nil -- AP_Mission resets a completed jump counter
        end
        -- Even a skipped jump breaks a straight rejoin leg in AP_Mission.
        s.jumped = true
        return
    end
    s.chain = 0
    if cmd == MAV_CMD_DO_SET_HOME and s.flying then
        return -1 -- later home-relative altitudes would change
    end
    local land = cmd == MAV_CMD_NAV_LAND or cmd == MAV_CMD_NAV_VTOL_LAND
    -- Match AP_Mission::is_nav_cmd, including NAV commands above MAV_CMD_NAV_LAST.
    local nav = cmd <= MAV_CMD_NAV_LAST or cmd == MAV_CMD_NAV_SET_YAW_SPEED
                or cmd == MAV_CMD_NAV_SCRIPT_TIME or cmd == MAV_CMD_NAV_ATTITUDE_TIME
    if cmd == MAV_CMD_DO_JUMP_TAG or cmd == MAV_CMD_DO_PARACHUTE then
        if s.flying then return -1 end
        -- Unsupported, but may end a return path Plane would select.
        if s.marker == MAV_CMD_DO_RETURN_PATH_START then
            finish_path()
        end
        return
    end
    local located = mission:cmd_has_location(cmd) and (item:x() ~= 0 or item:y() ~= 0 or item:z() ~= 0)
    if s.flying then
        if cmd == MAV_CMD_NAV_WAYPOINT or cmd == MAV_CMD_NAV_LOITER_TURNS or cmd == MAV_CMD_NAV_LOITER_TIME
            or cmd == MAV_CMD_NAV_LOITER_TO_ALT or land then
            if not located and (land or not mission:cmd_has_location(cmd)) then
                return -1
            end
            if (cmd == MAV_CMD_NAV_LOITER_TIME or cmd == MAV_CMD_NAV_LOITER_TO_ALT)
                and (param:get("Q_GUIDED_MODE") or 0) ~= 0 then
                return -1 -- Plane loiters in VTOL mode
            end
            local loc, alt = nav_point(i, item, cmd)
            if retry(i) then return end
            -- Plane also uses vertical landing for NAV_LAND unless Q_OPTIONS bit 2 allows FW land.
            if cmd == MAV_CMD_NAV_LAND and (param:get("Q_ENABLE") or 0) > 0
                and ((param:get("Q_OPTIONS") or 0) & Q_OPTION_ALLOW_FW_LAND) == 0 then
                cmd = MAV_CMD_NAV_VTOL_LAND
            end
            if item:command() == MAV_CMD_NAV_VTOL_LAND
                and (((param:get("Q_OPTIONS") or 0) & Q_OPTION_MISSION_LAND_FW_APPROACH) ~= 0
                     or item:param1() == NAV_VTOL_LAND_OPTIONS_FW_SPIRAL_APPROACH) then
                return -1 -- fixed-wing spiral approach is not modelled
            end
            if cmd == MAV_CMD_NAV_VTOL_LAND then
                local q_options = param:get("Q_OPTIONS") or 0
                local approach = param:get("Q_APPROACH_DIST") or 0
                if (q_options & Q_OPTION_DISABLE_APPROACH) ~= 0
                    or (approach > 0 and s.loc:get_distance(loc) < approach) then
                    return -1 -- VTOL flight from the previous waypoint
                end
            end
            if not alt or not fly(loc, alt, cmd, item) then
                return -1
            end
            if land then
                return max(0, s.pct - 100 * s.used / s.capacity)
            end
        elseif cmd == MAV_CMD_DO_CHANGE_SPEED and item:param1() == SPEED_TYPE_AIRSPEED then
            local speed = item:param2()
            if speed == -2 then
                speed = s.cruise
            elseif speed < param:get("AIRSPEED_MIN") or speed > param:get("AIRSPEED_MAX") then
                return -- Plane ignores airspeed targets outside its limits
            end
            if not set_speed(speed) then
                return -1
            end
        elseif cmd == MAV_CMD_DO_VTOL_TRANSITION and item:param1() ~= MAV_VTOL_STATE_FW then
            return -1 -- VTOL flight is not modelled
        elseif nav then
            return -1 -- unsupported NAV, including indefinite loiter
        end
    elseif s.marker == MAV_CMD_DO_LAND_START then
        -- An empty DO_LAND_START takes its position from the next NAV.
        if (i == s.marker_index and located) or nav then
            if located then
                local loc, alt = point(i, item)
                if retry(i) then return end
                score(i, item, loc, alt)
                if not s.best or s.dist < s.best then
                    s.best, s.join = s.dist, s.marker_index
                end
            end
            s.index = nil
        end
    else
        if located and item:x() == 0 and item:y() == 0 then
            -- AP_Mission restarts the leg search from the next location.
            s.prev, s.prev_alt, s.restart = nil, nil, true
        elseif located and (nav or not JOIN_MID_LEG) then
            local loc, alt = point(i, item)
            if retry(i) then return end
            score(i, item, loc, alt)
        end
        if land or cmd == MAV_CMD_DO_LAND_START then
            finish_path()
        end
    end
end

local function calculate()
    if not s then
        started = millis()
        begin()
    end
    ---@type number|nil
    local result = -1
    if s then
        s.missing, s.retrying = false, false
        -- Share the Lua thread with other scripts. Each callback does at most
        -- eight steps of marker scanning, leg scoring or route integration.
        -- A step can process a DO command or a jump instead of a waypoint.
        for _ = 1, STEPS_PER_CALLBACK do
            result = step()
            if result or s.retrying then
                break
            end
        end
        if result and s.version ~= mission_version() then
            return -1
        end
    end
    return result
end

local last_error_ms = -30000
local function update()
    local ok, result = pcall(calculate)
    if not ok then
        local now = millis():toint()
        if now - last_error_ms > 30000 then
            last_error_ms = now
            gcs:send_text(4, "BLND: " .. tostring(result))
        end
        result = -1
    end
    if not result then
        -- Yield for 10 ms between batches, or longer for terrain disk I/O.
        if s.retrying then
            return update, 100
        end
        return update, 10
    end
    -- The vehicle may have disarmed while the calculation yielded.
    if result >= 0 and not arming:is_armed() then
        result = -1
    end
    gcs:send_named_float("BATT_LAND", result)
    if s and result >= 0 and logger then
        pcall(logger.write, logger, "BLND", "Join,Used,Pct", "Hff", s.join, s.used, result)
    end
    s = nil
    return update, max(10, 4000 - (millis() - started):toint())
end

return update, 1000
