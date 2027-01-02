-- Replace the mission and search for its landing sequence in the same call,
-- while the new mission has not been indexed yet. A change of SCR_USER1 to N
-- creates N waypoints followed by a DO_LAND_START and a waypoint.

local USER1 = Parameter("SCR_USER1")
local last = USER1:get()

local NAV_WAYPOINT = 16
local DO_LAND_START = 189
local FRAME_RELATIVE = 3

local function item(seq, command, lat, lng, alt)
    local i = mavlink_mission_item_int_t()
    i:seq(seq)
    i:frame(FRAME_RELATIVE)
    i:command(command)
    i:x(lat)
    i:y(lng)
    i:z(alt)
    return i
end

function update()
    local count = USER1:get()
    if count ~= last then
        last = count
        count = math.floor(count)
        local here = ahrs:get_location()
        if count > 0 and here then
            local lat = here:lat()
            local lng = here:lng()
            mission:clear()
            mission:set_item(0, item(0, NAV_WAYPOINT, lat, lng, 0))
            for n = 1, count do
                mission:set_item(n, item(n, NAV_WAYPOINT, lat, lng + n, 50))
            end
            mission:set_item(count + 1, item(count + 1, DO_LAND_START, lat, lng, 0))
            mission:set_item(count + 2, item(count + 2, NAV_WAYPOINT, lat + 5000, lng, 0))
            local found = mission:jump_to_landing_sequence()
            gcs:send_text(6, string.format("Landing search found=%s current=%u", tostring(found), mission:get_current_nav_index()))
        end
    end
    return update, 100
end

return update, 100
