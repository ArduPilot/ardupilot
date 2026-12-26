-- Replace one mission item in place so the mission index has to follow a
-- single item write. SCR_USER2 is the item index and a change of SCR_USER1
-- sets its command to that number. Command 22 (takeoff) gets zero altitude.

local TAKEOFF = 22

local USER1 = Parameter("SCR_USER1")
local USER2 = Parameter("SCR_USER2")
local last_command = USER1:get()

function update()
    local command = USER1:get()
    if command ~= last_command then
        last_command = command
        local index = math.floor(USER2:get())
        local item = mission:get_item(index)
        if item then
            item:command(command)
            if command == TAKEOFF then
                item:z(0)
            end
            if mission:set_item(index, item) then
                gcs:send_text(0, string.format("Edited item %u to %u", index, command))
            else
                gcs:send_text(0, string.format("Failed to edit item %u", index))
            end
        end
    end
    return update, 100
end

return update, 100
