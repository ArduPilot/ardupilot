-- Copter only: registers Guided-based custom mode 100 "GuidedTest" and sends it a
-- position target when SCR_USER1 changes while the mode is active:
--   1: set_target_pos_NED() 20 m north of the EKF origin, 10 m up
--   2: set_target_location() 20 m east of home, 10 m above home
-- Used to check that position targets reach a Guided-based custom mode.

local MODE_NUMBER = 100
local state = assert(vehicle:register_custom_mode(MODE_NUMBER, "GuidedTest", "GTST"))
state:allow_entry(true)

local last_sent = 0

local function update()
    local target = param:get('SCR_USER1')
    if vehicle:get_mode() ~= MODE_NUMBER or target == nil or target == last_sent then
        return update, 100
    end

    local ok = false
    if target == 1 then
        local pos = Vector3f()
        pos:x(20)
        pos:z(-10)
        ok = vehicle:set_target_pos_NED(pos, false, 0, false, 0, false, false)
    elseif target == 2 then
        local loc = ahrs:get_home()
        loc:offset(0, 20)
        loc:alt(loc:alt() + 1000)
        ok = vehicle:set_target_location(loc)
    end

    if ok then
        last_sent = target
        gcs:send_text(6, string.format("GuidedTest: sent target %d", target))
    end
    return update, 100
end

return update, 1000
