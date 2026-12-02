local ORCAMotor = require("ORCAMotor")

-- Connect mock responder to the simulated device end of protocol 28, instance 0
local sim_port = assert(serial:find_simulated_device(28, 0), "Could not find sim serial device")
sim_port:begin(19200)

-- Instantiate ORCAMotor on scripting port 0, instance 1 (creates ORCA1_* params)
local motor = ORCAMotor.new(0, 1)

local crc_hi_lookup = {
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0,
    0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
    0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40
};

local crc_lo_lookup = {
    0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7, 0x05, 0xC5, 0xC4,
    0x04, 0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E, 0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09,
    0x08, 0xC8, 0xD8, 0x18, 0x19, 0xD9, 0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD,
    0x1D, 0x1C, 0xDC, 0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3,
    0x11, 0xD1, 0xD0, 0x10, 0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32, 0x36, 0xF6, 0xF7,
    0x37, 0xF5, 0x35, 0x34, 0xF4, 0x3C, 0xFC, 0xFD, 0x3D, 0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A,
    0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38, 0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE,
    0x2E, 0x2F, 0xEF, 0x2D, 0xED, 0xEC, 0x2C, 0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26,
    0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0, 0xA0, 0x60, 0x61, 0xA1, 0x63, 0xA3, 0xA2,
    0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4, 0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F,
    0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 0x69, 0xA9, 0xA8, 0x68, 0x78, 0xB8, 0xB9, 0x79, 0xBB,
    0x7B, 0x7A, 0xBA, 0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C, 0xB4, 0x74, 0x75, 0xB5,
    0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0, 0x50, 0x90, 0x91,
    0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97, 0x55, 0x95, 0x94, 0x54, 0x9C, 0x5C,
    0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E, 0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98, 0x88,
    0x48, 0x49, 0x89, 0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
    0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83, 0x41, 0x81, 0x80,
    0x40
};

-- Return low, high as Modbut RTU is little endian only for CRC
local function calc_crc(byte_array, num_bytes)
    local crc_hi = 0xFF
    local crc_lo = 0xFF
    local len = num_bytes or #byte_array
    for i = 1, len do
        local idx = (crc_hi ~ byte_array[i]) + 1
        crc_hi = crc_lo ~ crc_hi_lookup[idx]
        crc_lo = crc_lo_lookup[idx]
    end
    return crc_lo & 0xFF, crc_hi & 0xFF
end

local function pack_i32_be(val)
    if val < 0 then val = val + 0x100000000 end
    return (val >> 24) & 0xFF, (val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF
end

-- Mock ORCA hardware state
local sim_pos_um = 0
local sim_force_mN = 0
local sim_mode = 1
local rx_buf = {}
local sim_kin_running = 0
local sim_kin_id = 0
local sim_autozero_running = 0
local sim_req_ms = 0
local sim_error = 0

-- If more bytes are received than expected, move them to beginning of rx_buf
local function consume_rx(n)
    local remaining = #rx_buf - n
    if remaining > 0 then
        table.move(rx_buf, n + 1, #rx_buf, 1)
    end
    for i = #rx_buf, remaining + 1, -1 do
        rx_buf[i] = nil
    end
end

local function step_mock_orca()
    while sim_port:available():toint() > 0 do
        table.insert(rx_buf, sim_port:read())
    end

    -- Smallest possible message
    if #rx_buf < 7 then return end

    -- On CRC failed, ORCA does not reply
    local recv_crc_lo, recv_crc_hi = calc_crc(rx_buf, #rx_buf - 2)
    if rx_buf[#rx_buf] ~= recv_crc_hi or rx_buf[#rx_buf - 1] ~= recv_crc_lo then
        gcs:send_text(4, "ORCA_TEST: Driver sent invalid CRC")
        return
    end

    local slave_id, fn = rx_buf[1], rx_buf[2]

    -- Write Single Register (0x06): 8-byte TX -> echo first 6 bytes + CRC
    if fn == 0x06 and #rx_buf >= 8 then
        if #rx_buf < 8 then return end
        local reg = (rx_buf[3] << 8) | rx_buf[4]
        local val = (rx_buf[5] << 8) | rx_buf[6]

        -- Track mode changes written directly to CTRL_REG_3
        -- Force, position, and sleep are sent with Extended Motor Command (0x66)
        if reg == 3 then
            sim_mode = val & 0xFF
            sim_req_ms = millis():toint()
            -- Simulate starting an autozero or kinematic routine
            if sim_mode == 5 then
                sim_kin_running = 1
                sim_kin_id = 1
            elseif sim_mode == 55 then
                sim_autozero_running = 1
            end
        end

        local resp = { slave_id, fn, rx_buf[3], rx_buf[4], rx_buf[5], rx_buf[6] }
        resp[7], resp[8] = calc_crc(resp)
        sim_port:writestring(string.char(table.unpack(resp)))
        consume_rx(8)

        -- Read Single Register (0x07): 8-byte TX -> respond with 7 bytes
        -- In the Lua driver, this is only called to check position sign (ORCA reg 152), so send back 0 for this test
    elseif fn == 0x03 and #rx_buf >= 8 then
        local resp = { slave_id, fn, 2, 0, 0 }
        resp[6], resp[7] = calc_crc(resp)
        sim_port:writestring(string.char(table.unpack(resp)))
        consume_rx(8)

        -- Write Multi Register (0x10): wait for full frame (9 + byte_count = 13 bytes for 2 regs)
        -- Bytes 5 & 6 of the request already hold the big-endian register count (0x00, 0x02)
    elseif fn == 0x10 then
        local frame_len = 9 + rx_buf[7]
        if #rx_buf >= frame_len then
            local resp = { slave_id, fn, rx_buf[3], rx_buf[4], rx_buf[5], rx_buf[6] }
            resp[7], resp[8] = calc_crc(resp)
            sim_port:writestring(string.char(table.unpack(resp)))
            consume_rx(frame_len)
        end

        -- ORCA Extended Motor Command (0x66): 11-byte TX -> 42-byte RX
    elseif fn == 0x66 and #rx_buf >= 11 then
        local cmd_mode = rx_buf[3]
        local raw_u32 = (rx_buf[4] << 24) | (rx_buf[5] << 16) | (rx_buf[6] << 8) | rx_buf[7]
        local cmd_data = raw_u32 >= 0x80000000 and (raw_u32 - 0x100000000) or raw_u32

        if cmd_mode == 0x03 then
            sim_mode = 3
            sim_pos_um = cmd_data
        elseif cmd_mode == 0x02 then
            sim_mode = 2
            sim_force_mN = cmd_data
        elseif cmd_mode == 0x01 then
            sim_mode = 1
        end

        local f1, f2, f3, f4 = pack_i32_be(sim_force_mN)
        local p1, p2, p3, p4 = pack_i32_be(sim_pos_um)

        local resp = {
            slave_id, 0x66,                            -- Device address and fn code
            f1, f2, f3, f4,                            -- Force
            p1, p2, p3, p4,                            -- Position
            0, 0, 0, 120,                              -- Speed
            0, 0, 0, 15,                               -- Acceleration
            0, 32,                                     -- Board temp
            0, 35,                                     -- Coil temp
            0x5D, 0xC0,                                -- Voltage
            0, 15,                                     -- Power
            0, sim_mode,                               -- Current mode
            0, 0,                                      -- Kinematic status
            0, 1,                                      -- Kinematic count
            (sim_error >> 8) & 0xFF, sim_error & 0xFF, -- Errors
            0, 0,                                      -- Motor Status
            0, 0,                                      -- Register read 1
            0, 0                                       -- Register read 2
        }
        resp[41], resp[42] = calc_crc(resp)
        sim_port:writestring(string.char(table.unpack(resp)))
        consume_rx(11)

        -- ORCA Motor Read Stream (0x68): 7-byte TX -> 24-byte RX
    elseif fn == 0x68 then
        -- Request PDU: [Slave(1), 0x68(1), RegHi(1), RegLo(1), Width(1), CRC(2)] = 7 bytes
        local reg_addr = (rx_buf[3] << 8) | rx_buf[4]
        local reg_width = rx_buf[5]
        local reg_val_u32 = 0

        -- Allow the routines to "run" for 1 second
        if (millis():toint() - sim_req_ms > 1000) then
            sim_kin_running = 0
            sim_autozero_running = 0
        end
        if reg_addr == 319 then
            -- Kinematic status: bit 15 = running/not running, bits 0..14 = routine ID
            reg_val_u32 = ((sim_kin_running & 0x01) << 15) | (sim_kin_id & 0x7FFF)
        elseif reg_addr == 321 then
            -- Motor status: 3-bit field, middle bit determines if auto zero is running
            reg_val_u32 = ((sim_autozero_running & 0x01) << 1) & 0x07
        end

        -- If width == 1 (16-bit), first 2 bytes are guaranteed zeros; if width == 2, all 4 bytes used
        local r1, r2, r3, r4 = 0, 0, (reg_val_u32 >> 8) & 0xFF, reg_val_u32 & 0xFF
        if reg_width == 2 then
            r1 = (reg_val_u32 >> 24) & 0xFF
            r2 = (reg_val_u32 >> 16) & 0xFF
        end

        local p1, p2, p3, p4 = pack_i32_be(sim_pos_um)
        local f1, f2, f3, f4 = pack_i32_be(sim_force_mN)

        -- Response PDU: 23 payload bytes + 2 CRC bytes = 25 bytes total
        local resp = {
            slave_id,                                 -- Byte 1: Device Address (0x01)
            0x68,                                     -- Byte 2: Function Code (0x68)
            r1, r2, r3, r4,                           -- Bytes 3..6: Read Register Value (4B)
            sim_mode & 0xFF,                          -- Byte 7: Mode of Operation (1B)
            p1, p2, p3, p4,                           -- Bytes 8..11: Position Value in um (4B)
            f1, f2, f3, f4,                           -- Bytes 12..15: Force Value in mN (4B)
            0x00, 15,                                 -- Bytes 16..17: Power Value in W (2B, 15W)
            35,                                       -- Byte 18: Temperature Value in C (1B, 35C)
            0x5D, 0xC0,                               -- Bytes 19..20: Voltage Value in mV (2B, 24000mV)
            (sim_error >> 8) & 0xFF, sim_error & 0xFF -- Bytes 21..22: Errors
        }
        resp[23], resp[24] = calc_crc(resp)
        sim_port:writestring(string.char(table.unpack(resp)))
        consume_rx(7)
    else
        -- Log unexpected function codes or header misalignment immediately
        gcs:send_text(4, string.format("ORCA_TEST: unexpected rx byte1=%d fn=%d len=%d", slave_id, fn, #rx_buf))
        consume_rx(#rx_buf)
    end
end

local stage = 0

-- Test harness that will output required GCS messages for Rover autotest to ingest
function update()
    step_mock_orca()
    motor:update()
    step_mock_orca()

    -- Stage 0: Confirm parameter creation and wait for AutoTest to trigger ORCA1_ENABLE=1
    if stage == 0 then
        if motor.params.enable:get() == 1 then
            motor:load_params()
            gcs:send_text(6, "ORCA_TEST: params queued")
            stage = 1
        end

        -- Stage 1: Wait for register write queue to complete, then command position
    elseif stage == 1 then
        if #motor.queue == 0 then
            gcs:send_text(6, "ORCA_TEST: params written")
            motor:set_target_position_um(75000)
            stage = 2
        end

        -- Stage 2: Verify parsed telemetry reflects target position and switch to Force mode
    elseif stage == 2 then
        if motor.state.position_um == 75000 and motor.state.mode == 3 then
            gcs:send_text(6, "ORCA_TEST: position verified")
            motor:set_target_force_mN(-15000)
            stage = 3
        end

        -- Stage 3: Verify signed 32-bit force telemetry and then set up a kinematic routine
    elseif stage == 3 then
        if motor.state.force_mN == -15000 and motor.state.mode == 2 then
            gcs:send_text(6, "ORCA_TEST: force verified")
            motor:set_kin_motion(0, 50000, 1100, 50, ORCAMotor.KIN_SHAPE.MAX_SMOOTHING, true, 1)
            motor:set_kin_motion(1, 120000, 1000, 73, ORCAMotor.KIN_SHAPE.MIN_POWER, false, 0)
            motor:set_kin_home(0)
            motor:set_target_mode(ORCAMotor.MODE.KINEMATIC)
            stage = 4
        end

        -- Stage 4: Verify the completion of a kinematic routine (status goes from WAITING -> RUNNING -> DONE)
    elseif stage == 4 then
        if motor.kin_motion.status == ORCAMotor.KIN_STATUS.DONE then
            gcs:send_text(6, "ORCA_TEST: kinematics verified")
            motor:set_target_mode(ORCAMotor.MODE.AUTO_ZERO)
            stage = 5
        end

        -- Stage 5: Verify the completion of an auto zero routine
    elseif stage == 5 then
        if motor.state.mode == 1 then
            gcs:send_text(6, "ORCA_TEST: auto zero verified")
            sim_error = 1280                    -- Simulate a voltage error (1024) + power exceeded (256)
            motor:set_target_position_um(55000) -- Try to move the motor to a position when there's an error
            stage = 6
        end

        -- Stage 6: Verify that errors produced by the motor are identified
    elseif stage == 6 then
        -- Power exceeded error handler forces motor to sleep
        if motor.last_err == 1280 and motor.state.mode == ORCAMotor.MODE.SLEEP then
            gcs:send_text(6, "ORCA_TEST: error detection passed")
            stage = 7
        end
    end
    return update, 50
end

gcs:send_text(6, "ORCA_TEST: loaded")
return update()
