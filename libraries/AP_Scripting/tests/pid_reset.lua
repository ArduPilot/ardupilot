-- A reset must not integrate the time spent inactive, even on a short pause.
local pid = require("pid").PID_controller(0, 1, 0, 1, -10, 10)
pid.update(0, 0)

local function check_integration()
    assert(pid.update(1, 0) > 1.25, "PID did not resume integration")
    print("PID reset test passed")
end

local function check_reset()
    pid.reset(0.25)
    assert(pid.update(1, 0) == 1.25, "PID integrated across reset")
    return check_integration, 100
end

return check_reset, 200
