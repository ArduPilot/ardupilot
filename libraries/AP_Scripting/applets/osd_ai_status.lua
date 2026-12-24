local MAV_SEVERITY = {EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7}

local MAVLINK2_MAGIC = 0xFD
local NAMED_VALUE_INT_ID = 252
local NAMED_VALUE_INT_CRC_EXTRA = 44
local NAMED_VALUE_INT_VALUE_OFFSET = 17
local RX_QUEUE_LEN = 10

local STATUS_NAME = "AI_STATUS"
local STATUS_TEXT = {[0]="SEARCH", [1]="DETECTED"}
local STATUS_TIMEOUT_TEXT = "NO DATA"
local STATUS_TIMEOUT_MS = 2000

local OSD_COL = 2
local OSD_ROW = 10
local OSD_NUM_DISPLAY_SCREENS = 4

local START_DELAY_MS = 5000
local UPDATE_INTERVAL_MS = 100

local status_text = nil
local status_ms = nil

mavlink:init(RX_QUEUE_LEN, 1)
mavlink:register_rx_msgid(NAMED_VALUE_INT_ID)

local function crc_valid(msg)
    local checksum, magic, len = string.unpack("<HBB", msg)
    local data
    if magic == MAVLINK2_MAGIC then
        data = msg:sub(4, 12 + len)
    else
        data = msg:sub(4, 4) .. msg:sub(7, 10) .. msg:sub(13, 12 + len)
    end
    data = data .. string.char(NAMED_VALUE_INT_CRC_EXTRA)

    local crc = 0xFFFF
    for i = 1, #data do
        local tmp = data:byte(i) ~ (crc & 0xFF)
        tmp = (tmp ~ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ~ (tmp << 8) ~ (tmp << 3) ~ (tmp >> 4)) & 0xFFFF
    end
    return crc == checksum
end

local function receive_status()
    for _ = 1, RX_QUEUE_LEN do
        local msg, _, timestamp_ms = mavlink:receive_chan()
        if not msg then
            return
        end
        local value, name = string.unpack("<i4c10", msg, NAMED_VALUE_INT_VALUE_OFFSET)
        if name:match("^[^\0]*") == STATUS_NAME and STATUS_TEXT[value] and crc_valid(msg) then
            status_text = STATUS_TEXT[value]
            status_ms = timestamp_ms
        end
    end
end

local function get_display_text()
    if not status_ms or millis() - status_ms > STATUS_TIMEOUT_MS then
        return STATUS_TIMEOUT_TEXT
    end
    return status_text
end

local function update()
    receive_status()

    osd:draw_screen()
    if not osd:display_disabled() and osd:get_screen() < OSD_NUM_DISPLAY_SCREENS then
        osd:write(OSD_COL, OSD_ROW, get_display_text())
    end
    osd:flush()

    return update, UPDATE_INTERVAL_MS
end

gcs:send_text(MAV_SEVERITY.INFO, "OSD AI status loaded")

return update, START_DELAY_MS
