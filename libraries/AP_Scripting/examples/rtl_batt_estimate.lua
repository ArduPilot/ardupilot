-- QuadPlane battery remaining after a commanded RTL (RTL_AUTOLAND 1, 2 or 4).
-- BATT_LAND reports the first battery's remaining percentage every 4 s.
-- Zero includes exhaustion. An unavailable estimate is -1, sent once on
-- disarm, otherwise every cycle. BLND logs the join index, mAh and %.
-- Calculations time out after 5 s and retry 30 s later.
--
-- Assumes constant wind (ignored in turns and vertical descent), no rally
-- diversion, failsafe override, QRTL or go-around. Plane 4.7 lacks wind validity.
-- Jump counters start fresh and must fit the board's tracking slots (15 or 100).
-- RTL_AUTOLAND 1 requires a single DO_LAND_START. Modes 1 and 2 exclude
-- finite jumps before the first landing NAV. VTOL assumes Q_APPROACH_DIST=0.
-- LOITER_TURNS assumes the default NAVL1_LIM_BANK.
-- VTOL descent ends at the landing altitude, as Plane does without a rangefinder.
-- Unsupported routes include VTOL before the approach, spiral approaches,
-- DO_SET_HOME, conditional commands and a retained ALT_OFFSET.
--
-- Set BLND_CRUISE_W and BLND_HOVER_W to enable. Check BLND_CELLS and tune
-- the model for your aircraft. Power changes below are fractions of cruise
-- power, based on a 12S ARACE Phoenix (605 W at 20 m/s, 2200 W hover).
-- The linear speed fit is local to cruise. Speeds in m/s, heights in metres.
local model = {
    speed_per_mps = 0.083,
    tas_scale = 1.06,           -- measured TAS / (EAS * EAS2TAS)
    climb_per_mps = 0.34,
    descent_per_mps = 0.31,
    glide_fraction = 0.15,
    climb_mps = 3.5,
    sink_mps = 3,
    loiter_exit_s = 12,         -- alignment after LOITER_TO_ALT
    transition_s = 6,           -- equivalent hover time for braking/settling
    pack_v_per_pct = 0.16,      -- average resting voltage drop per % used, 12S
    pack_min_v = 34,            -- bound the extrapolation near empty
    pack_ohms = 0.026,
}

local PARAM_TABLE_KEY = 184
assert(param:add_table(PARAM_TABLE_KEY, "BLND_", 5))
local function setting(index, name, default)
    assert(param:add_param(PARAM_TABLE_KEY, index, name, default))
    return Parameter("BLND_" .. name)
end
--[[
  // @Param: BLND_CRUISE_W
  // @DisplayName: Cruise power
  // @Description: Level flight power at AIRSPEED_CRUISE. Zero disables estimation.
  // @Units: W
  // @Range: 0 5000
  // @User: Advanced
--]]
local cruise_w = setting(1, "CRUISE_W", 0)
--[[
  // @Param: BLND_HOVER_W
  // @DisplayName: Hover power
  // @Description: Average power during the VTOL descent. Zero disables estimation.
  // @Units: W
  // @Range: 0 20000
  // @User: Advanced
--]]
local hover_w = setting(2, "HOVER_W", 0)
--[[
  // @Param: BLND_TRANS_S
  // @DisplayName: Transition time
  // @Description: Equivalent hover time for approach slowdown, braking, settling and about 5 s at minimum throttle during land detection.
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

--[[
  // @Param: BLND_CELLS
  // @DisplayName: Series cells
  // @Description: Number of cells in series for voltage, discharge slope and pack resistance
  // @Range: 1 24
  // @Increment: 1
  // @User: Advanced
--]]
local cells = setting(5, "CELLS", 12)

local MAV_CMD_NAV_WAYPOINT = 16
local MAV_CMD_NAV_LOITER_TURNS = 18
local MAV_CMD_NAV_LOITER_TIME = 19
local MAV_CMD_NAV_LAND = 21
local MAV_CMD_NAV_LOITER_TO_ALT = 31
local MAV_CMD_NAV_VTOL_LAND = 85
local MAV_CMD_NAV_LAST = 95
local MAV_CMD_CONDITION_DELAY = 112
local MAV_CMD_CONDITION_DISTANCE = 114
local MAV_CMD_DO_JUMP = 177
local MAV_CMD_DO_CHANGE_SPEED = 178
local MAV_CMD_DO_SET_HOME = 179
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
local SPEED_TYPE_GROUNDSPEED = 1
local MAV_VTOL_STATE_FW = 4
local NAV_VTOL_LAND_OPTIONS_FW_SPIRAL_APPROACH = 1

local ALT_FRAME_ABSOLUTE = 0
local RTL_THEN_DO_LAND_START = 1
local RTL_IMMEDIATE_DO_LAND_START = 2
local RTL_DO_RETURN_PATH_START = 4
local Q_ENABLE_VTOL_AUTO = 2
local Q_OPTION_ALLOW_FW_LAND = 1 << 2
local Q_OPTION_MISSION_LAND_FW_APPROACH = 1 << 4
local Q_OPTION_DISABLE_APPROACH = 1 << 16
local LOITER_RADIUS_DEFAULT = 60
local FLIGHT_OPTION_RESET_ALT_OFFSET = 1 << 17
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
local MAX_NAV_SEARCH = 255 -- AP_Mission::advance_current_nav_cmd and get_next_nav_cmd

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
        return ahrs:get_wind()
    end
    -- Plane 4.7 has only the original binding.
    ---@diagnostic disable-next-line: deprecated
    return ahrs:wind_estimate()
end

-- Cache raw heights so the route need not fit in AP_Terrain's RAM cache.
-- Sample the reference correction once per calculation using its cached home.
local function terrain_height(i, loc)
    if not s.terrain_offset then
        local raw = terrain:height_amsl(s.home, false)
        local corrected = raw and terrain:height_amsl(s.home, true)
        if not corrected then return end
        s.terrain_offset = corrected - raw
    end
    local h = ground[i]
    if not h or h.lat ~= loc:lat() or h.lng ~= loc:lng() then
        local height = terrain:height_amsl(loc, false)
        if not height then return end
        h = {lat = loc:lat(), lng = loc:lng(), alt = height}
        ground[i] = h
    end
    return h.alt + s.terrain_offset
end

local function point(i, item)
    local loc = Location()
    loc:lat(item:x())
    loc:lng(item:y())
    local frame, alt = item:frame(), item:z()
    if frame == MAV_FRAME_GLOBAL_RELATIVE_ALT or frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT then
        alt = alt + s.home_alt
    elseif frame == MAV_FRAME_GLOBAL_TERRAIN_ALT or frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT then
        if not terrain or not terrain:enabled() then
            return loc, nil
        end
        local height = terrain_height(i, loc)
        if not height then
            s.retrying = true
            return loc, nil
        end
        alt = alt + height
    end
    return loc, alt
end

-- Plane sanitizes loiters before set_next_WP handles zero coordinates.
local function nav_point(i, item, cmd)
    local here = item:x() == 0 and item:y() == 0
    local loiter = cmd == MAV_CMD_NAV_LOITER_TURNS or cmd == MAV_CMD_NAV_LOITER_TIME
        or cmd == MAV_CMD_NAV_LOITER_TO_ALT
    local frame = item:frame()
    local terrain_frame = frame == MAV_FRAME_GLOBAL_TERRAIN_ALT or frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT
    local relative = frame == MAV_FRAME_GLOBAL_RELATIVE_ALT or frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    if here and item:z() == 0 and not loiter then
        return s.loc:copy(), s.alt
    end
    if terrain_frame and (here or (loiter and item:z() == 0)) then
        return s.loc:copy(), nil -- current height above terrain is not modelled
    end
    local loc, alt = point(i, item)
    if loiter and relative and item:z() == 0 then
        alt = s.alt
    end
    return here and s.loc:copy() or loc, alt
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
    local v = s.volts - s.pack_scale * model.pack_v_per_pct * s.used * 100 / s.capacity
    local floor_v = model.pack_min_v * s.pack_scale
    local loaded = max(floor_v, v - s.pack_scale * model.pack_ohms * watts / max(v, floor_v))
    s.used = s.used + watts * seconds / (3.6 * loaded)
end

local function fly(loc, alt, cmd, item)
    local ne = s.loc:get_distance_NE(loc)
    local n, e = ne:x(), ne:y()
    local distance = sqrt(n*n + e*e)
    -- Plane flies param3 metres past a waypoint along the leg.
    local passby = cmd == MAV_CMD_NAV_WAYPOINT and item and min(255, math.floor(item:param3())) or 0
    if passby > 0 and distance > 0 then
        local k = passby / distance
        loc = loc:copy()
        loc:offset(n * k, e * k)
        n, e, distance = n * (1 + k), e * (1 + k), distance + passby
    end
    -- Adjust the current AHRS conversion for the altitude of this leg.
    local scale = s.tas_scale * s.eas2tas * (1 + TAS_FRACTION_PER_M * (s.alt - s.start_alt))
    -- get_land_airspeed_ms starts a long VTOL approach at cruise regardless
    -- of DO_CHANGE_SPEED. Approximate the final slowdown with BLND_TRANS_S.
    local eas = cmd == MAV_CMD_NAV_VTOL_LAND and s.cruise or s.eas
    local tas = eas * scale
    local time = 0
    if distance > 1 then
        local along = (s.wn*n + s.we*e) / distance
        local cross = (s.wn*e - s.we*n) / distance
        if abs(cross) >= tas then return false end
        local track = sqrt(tas*tas - cross*cross)
        local gs = track + along
        if s.min_gs > 0 then
            -- Plane measures the undershoot along the nose, then adds whole
            -- m/s of EAS. Approximate one correction without hysteresis.
            local undershoot = s.min_gs - gs * track / tas
            local boost = max(0, min(s.max_eas - eas, math.floor(undershoot / scale + 0.5)))
            eas = eas + boost
            local boosted = eas * scale
            gs = sqrt(boosted*boosted - cross*cross) + along
        end
        if gs <= 0 then return false end
        time = distance / gs
    end

    -- MAV_CMD_NAV_VTOL_LAND holds the entry altitude until the vertical descent.
    local dz = cmd == MAV_CMD_NAV_VTOL_LAND and 0 or alt - s.alt
    local vertical = max(dz / s.climb_mps, -dz / s.sink_mps)
    if cmd == MAV_CMD_NAV_LOITER_TO_ALT then
        time = max(time, vertical) + model.loiter_exit_s
    elseif cmd == MAV_CMD_NAV_LOITER_TURNS then
        -- Plane uses its loiter radius, or a default, for radii up to 1 m.
        local radius = abs(item:param3())
        if radius <= 1 then
            radius = abs(param:get("WP_LOITER_RAD") or 0)
            if radius <= 1 then radius = LOITER_RADIUS_DEFAULT end
        end
        -- L1 scales radius with density, independent of BLND_TAS_SCALE.
        local eas2tas = s.eas2tas * (1 + TAS_FRACTION_PER_M * (alt - s.start_alt))
        time = time + 2 * math.pi * radius * eas2tas^2 * item:param1() / tas
    elseif cmd == MAV_CMD_NAV_LOITER_TIME then
        time = time + item:param1()
    end
    -- Carry unachieved altitude changes through short legs.
    dz = min(s.climb_mps * time, max(-s.sink_mps * time, dz))
    if time > 0 then
        local level = 1 + (eas - s.cruise) * model.speed_per_mps
        local extra = dz / time * (dz > 0 and model.climb_per_mps or model.descent_per_mps)
        consume(s.cruise_w * max(model.glide_fraction, level + extra), time)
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
        local settle = s.transition_s + max(0, param:get("Q_RTL_PAUSE_TIME") or 0)
        consume(s.hover_w, settle + max(0, height - final - blend) / down + t_blend + min(height, final) / slow)
    end
    return true
end

local function begin()
    local mode = param:get("RTL_AUTOLAND")
    if mode ~= RTL_THEN_DO_LAND_START and mode ~= RTL_IMMEDIATE_DO_LAND_START and mode ~= RTL_DO_RETURN_PATH_START then
        return
    end
    -- Plane only resets ALT_OFFSET on mode entry with FLIGHT_OPTIONS bit 17.
    if (param:get("ALT_OFFSET") or 0) ~= 0
        and ((param:get("FLIGHT_OPTIONS") or 0) & FLIGHT_OPTION_RESET_ALT_OFFSET) == 0 then
        return
    end
    -- Plane disallows QRTL with RTL_AUTOLAND.
    if param:get("Q_RTL_MODE") ~= 0 then return end
    -- AUTO starts in VTOL mode.
    if param:get("Q_ENABLE") == Q_ENABLE_VTOL_AUTO then return end
    local loc = ahrs:get_location()
    if not loc or not ahrs:home_is_set() or not loc:change_alt_frame(ALT_FRAME_ABSOLUTE) then
        return
    end
    if battery:num_instances() == 0 or not battery:healthy(0) then
        return
    end
    local capacity = battery:pack_capacity_mah(0) -- BATT_CAPACITY
    local pct = battery:capacity_remaining_pct(0)
    local mah = battery:consumed_mah(0)
    local volts = battery:voltage_resting_estimate(0)
    local eas = param:get("AIRSPEED_CRUISE")
    if capacity <= 0 or not pct or pct > 100 or volts <= 0 or not eas or eas <= 0 then
        return
    end
    -- Use sub-percent resolution when the monitor agrees with coulomb counting.
    local counted = mah and 100 * (1 - mah / capacity)
    if counted and abs(counted - pct) < 1 then
        pct = max(0, min(100, counted))
    end
    local wind, home = wind_estimate(), ahrs:get_home()
    local scale = tas_scale:get()
    if not scale or scale < 0.8 or scale > 1.2 then return end
    local series = cells:get()
    if not wind or not series or series < 1 or series > 24 or series % 1 ~= 0 then return end
    local alt = loc:alt() * 0.01
    s = {
        cruise_w = cruise_w:get() or 0, hover_w = hover_w:get() or 0, transition_s = transition_s:get() or -1,
        pack_scale = series / 12,
        climb_mps = min(model.climb_mps, param:get("TECS_CLMB_MAX") or 0),
        sink_mps = min(model.sink_mps, param:get("TECS_SINK_MAX") or 0),
        min_gs = param:get("MIN_GROUNDSPEED") or 0,
        min_eas = param:get("AIRSPEED_MIN"), max_eas = param:get("AIRSPEED_MAX"),
        capacity = capacity, pct = pct, volts = volts, used = 0,
        loc = loc, alt = alt, start_alt = alt, home = home, home_alt = home:alt() * 0.01,
        wn = wind:x(), we = wind:y(), cruise = eas, eas = eas, eas2tas = ahrs:get_EAS2TAS(), tas_scale = scale,
        mode = mode,
        marker = mode == RTL_DO_RETURN_PATH_START and MAV_CMD_DO_RETURN_PATH_START or MAV_CMD_DO_LAND_START,
        version = mission_version(), count = mission:num_commands(), scan = 1, budget = MAX_ROUTE_STEPS,
    }
    if s.cruise_w <= 0 or s.cruise_w > 5000 or s.hover_w <= 0 or s.hover_w > 20000
        or s.transition_s < 0 or s.transition_s > 60
        or s.climb_mps <= 0 or s.sink_mps <= 0 or not s.min_eas or not s.max_eas
        or s.eas2tas <= 0 then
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
    s.non_nav = 0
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
            s.loading = s.marker == MAV_CMD_DO_LAND_START
            follow(s.join)
            if s.rejoin then
                if not fly(s.rejoin.loc, s.rejoin.alt, MAV_CMD_NAV_WAYPOINT) then
                    return -1
                end
                s.index = s.join + 1
                return
            end
        else
            -- Checking IDs is cheaper than scoring or flying a leg.
            for i = s.scan, min(s.scan + 3, s.count - 1) do
                s.scan = i + 1
                local item = mission:get_item(i)
                if not item then return -1 end
                if item:command() == s.marker then
                    -- Plane chooses from the RTL loiter circle, not its centre.
                    if s.mode == RTL_THEN_DO_LAND_START and s.marker_index then return -1 end
                    s.marker_index, s.prev, s.dist = i, nil, nil
                    follow(i)
                    break
                end
            end
            return
        end
    end

    local i = s.index
    if i < 1 or i >= s.count or s.budget <= 0 then
        if s.flying then return -1 end
        -- Plane can select an unfinished return path, including one ended by
        -- an invalid jump. Following it gives -1 rather than another landing.
        if s.budget > 0 and s.marker == MAV_CMD_DO_RETURN_PATH_START then
            finish_path()
        else
            s.index = nil
        end
        return
    end
    local item = mission:get_item(i)
    if not item then return -1 end
    local cmd = item:command()
    s.index = i + 1
    local jump = cmd == MAV_CMD_DO_JUMP or cmd == MAV_CMD_DO_JUMP_TAG
    local land = cmd == MAV_CMD_NAV_LAND or cmd == MAV_CMD_NAV_VTOL_LAND
    local terminal = land or cmd == MAV_CMD_DO_LAND_START or cmd == MAV_CMD_DO_PARACHUTE
    -- get_next_cmd skips jumps and distance_to_mission_leg returns before
    -- decrementing search_remaining on the terminal command.
    if s.flying or (s.marker == MAV_CMD_DO_RETURN_PATH_START and not jump and not terminal) then
        s.budget = s.budget - 1
    end
    if jump then
        s.chain = s.chain + 1
        local target = item:param1()
        if cmd == MAV_CMD_DO_JUMP_TAG then
            target = mission.get_index_of_jump_tag and mission:get_index_of_jump_tag(target)
        end
        -- get_next_cmd validates even exhausted jumps before checking repeats.
        if s.chain > MAX_CONSECUTIVE_JUMPS or not target or target < 1 or target >= s.count then
            if s.flying then return -1 end
            if s.marker == MAV_CMD_DO_RETURN_PATH_START then
                finish_path()
            else
                s.index = nil
            end
            return
        end
        local done, repeats = s.jumps[i] or 0, item:param2()
        -- Loading DO_LAND_START and resuming AUTO can both consume repeats.
        if s.loading and repeats > 0 then return -1 end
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
    if s.flying and (cmd == MAV_CMD_DO_SET_HOME or cmd == MAV_CMD_CONDITION_DELAY
        or cmd == MAV_CMD_CONDITION_DISTANCE) then
        return -1 -- changed home or conditional timing of subsequent DO commands
    end
    -- Match AP_Mission::is_nav_cmd, including NAV commands above MAV_CMD_NAV_LAST.
    local nav = cmd <= MAV_CMD_NAV_LAST or cmd == MAV_CMD_NAV_SET_YAW_SPEED
                or cmd == MAV_CMD_NAV_SCRIPT_TIME or cmd == MAV_CMD_NAV_ATTITUDE_TIME
    if nav then s.loading = false end
    -- Each call to get_next_cmd returns one non-jump command. The NAV
    -- must be among the first 255, including an empty DO_LAND_START.
    if s.flying or s.marker == MAV_CMD_DO_LAND_START then
        s.non_nav = nav and 0 or s.non_nav + 1
        if s.non_nav >= MAX_NAV_SEARCH then
            if s.flying then return -1 end
            s.index = nil
            return
        end
    end
    if cmd == MAV_CMD_DO_PARACHUTE then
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
            if s.retrying then return end
            if not alt then return -1 end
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
                if (q_options & Q_OPTION_DISABLE_APPROACH) ~= 0 or approach > 0 then
                    return -1 -- QuadPlane can switch to VTOL during the approach
                end
            end
            if not fly(loc, alt, cmd, item) then
                return -1
            end
            if land then
                return max(0, s.pct - 100 * s.used / s.capacity)
            end
        elseif cmd == MAV_CMD_DO_CHANGE_SPEED and item:param1() == SPEED_TYPE_GROUNDSPEED then
            s.min_gs = item:param2()
        elseif cmd == MAV_CMD_DO_CHANGE_SPEED and item:param1() == SPEED_TYPE_AIRSPEED then
            local speed = item:param2()
            if speed == -2 then
                speed = s.cruise
            elseif speed < s.min_eas or speed > s.max_eas then
                return -- Plane ignores airspeed targets outside its limits
            end
            s.eas = speed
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
                if s.retrying then return end
                score(i, item, loc, alt)
                if not s.best or s.dist < s.best then
                    s.best, s.join = s.dist, s.marker_index
                end
            end
            s.index = nil
        end
    else
        if located and (nav or not JOIN_MID_LEG) then
            local loc, alt = point(i, item)
            if s.retrying then return end
            score(i, item, loc, alt)
            if item:x() == 0 and item:y() == 0 then
                -- Score the incoming leg before the next location restarts the search.
                s.prev, s.prev_alt, s.restart = nil, nil, true
            end
        end
        if terminal then
            finish_path()
        end
    end
end

local function expired()
    return (millis() - started):toint() >= 5000
end

local function calculate()
    if not s then
        started = millis()
        begin()
    end
    ---@type number|nil
    local result = -1
    if s then
        s.retrying = false
        -- Share the Lua thread with other scripts. Each callback does at most
        -- eight steps of marker scanning, leg scoring or route integration.
        -- A step can process a DO command or a jump instead of a waypoint.
        for _ = 1, STEPS_PER_CALLBACK do
            if expired() then return -1 end
            local index, budget = s.index, s.budget
            result = step()
            if s.retrying then
                -- Retry the same tile without spending a route step.
                s.index, s.budget = index, budget
                return
            end
            if result then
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
local active = false
local function update()
    -- Invalidate the last estimate once and avoid pre-arm terrain requests.
    if not arming:is_armed() then
        if active then
            gcs:send_named_float("BATT_LAND", -1)
            active, s, ground = false, nil, {}
        end
        return update, 4000
    end
    if (cruise_w:get() or 0) == 0 or (hover_w:get() or 0) == 0 then
        gcs:send_named_float("BATT_LAND", -1)
        active, s, ground = false, nil, {}
        return update, 4000
    end
    active = true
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
    -- Back off after a timeout instead of immediately repeating terrain requests.
    local timeout = expired()
    if timeout then
        result = -1
    end
    gcs:send_named_float("BATT_LAND", result)
    if s and result >= 0 and logger then
        pcall(logger.write, logger, "BLND", "Join,Used,Pct", "Hff", s.join, s.used, result)
    end
    s = nil
    if timeout then return update, 30000 end
    return update, max(10, 4000 - (millis() - started):toint())
end

return update, 1000
