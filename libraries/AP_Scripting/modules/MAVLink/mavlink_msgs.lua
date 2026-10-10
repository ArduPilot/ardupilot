-- Auto generated MAVLink parsing script
local mavlink_msgs = {}

---Lookup the message id for a given message name
---@param msgname string
---@return integer -- message id
function mavlink_msgs.get_msgid(msgname)
  local message_map = require("MAVLink/mavlink_msg_" .. msgname)
  if not message_map then
    error("Unknown MAVLink message " .. msgname)
  end
  return message_map.id
end

---True when this firmware passes messages with the MAVLink2.1 32 bit
---sysid mavlink_message_t layout. Older firmware uses a 1 byte sysid and
---has no trailing extended target fields, giving a 291 byte structure
---instead of 298 when MAVLINK_MAX_PAYLOAD_LEN has its default value of
---255, so the same script can work on both. Firmware using a reduced
---MAVLINK_MAX_PAYLOAD_LEN must pass the layout explicitly to decode().
---@param message any -- encoded message
---@return boolean
function mavlink_msgs.sysid32_layout(message, wide_sysid)
  if wide_sysid ~= nil then return wide_sysid end
  if #message < 298 and #message ~= 291 then
    error("Reduced MAVLink structures require an explicit wide_sysid layout")
  end
  return #message >= 298
end

---Return a object containing everything that is not the payload
---@param message any -- encoded message
---@return table
---@return integer -- offset of the payload in the message
function mavlink_msgs.decode_header(message, wide_sysid)
  -- build up a map of the result
  local result = {}

  result.checksum = string.unpack("<H", message, 1)

  -- id the MAVLink version
  local magic = string.unpack("<B", message, 3)
  if (magic == 0xFE) then -- mavlink 1
    result.protocol_version = 1
  elseif (magic == 0XFD) then --mavlink 2
    result.protocol_version = 2
  else
    error("Invalid magic byte")
  end

  -- fetch payload length
  result.payload_length = string.unpack("<B", message, 4)

  -- fetch the incompat/compat flags
  result.incompat_flags, result.compat_flags = string.unpack("<BB", message, 5)
  if result.protocol_version == 2 and (result.incompat_flags & 0xF8) ~= 0 then
    return nil
  end

  if not mavlink_msgs.sysid32_layout(message, wide_sysid) then
    -- older firmware with a 1 byte sysid in the structure
    result.seq, result.sysid, result.compid = string.unpack("<BBB", message, 7)
    result.msgid = string.unpack("<I3", message, 10)
    return result, 13
  end

  -- fetch seq/sysid/compid, sysid is 32 bits to support MAVLink2.1
  result.seq = string.unpack("<B", message, 7)
  result.sysid = string.unpack("<I4", message, 8)
  result.compid = string.unpack("<B", message, 12)

  -- fetch the message id
  result.msgid = string.unpack("<I3", message, 13)

  -- extended target from the MAVLink2.1 TARGET32 header. These
  -- are the final four bytes of the packed C structure, independent of
  -- MAVLINK_MAX_PAYLOAD_LEN
  if (result.incompat_flags & 0x04) ~= 0 then
    result.target_sysid = string.unpack("<I4", message, #message - 3)
  end

  return result, 16
end

-- generate the x25crc for a given buffer
---@param buffer string -- buffer to crc
---@return integer -- resulting crc 0 to 0xFFFF
function mavlink_msgs.generateCRC(buffer)
  -- generate the x25crc for a given buffer.
  local crc = 0xFFFF
  for i = 1, #buffer do
      local tmp = string.byte(buffer, i, i) ~ (crc & 0xFF)
      tmp = (tmp ~ (tmp << 4)) & 0xFF
      crc = (crc >> 8) ~ (tmp << 8) ~ (tmp << 3) ~ (tmp >> 4)
      crc = crc & 0xFFFF
  end
  return crc
end

-- Note that this does not parse the serial data, it parses the MAVLink 2 C structure `mavlink_message_t`
-- This structure is passed in by the ArduPilot bindings as a string
---@param message any -- encoded message
---@param msg_map table -- table containing message objects with keys of the message ID
---@param wide_sysid boolean|nil -- structure layout, see sysid32_layout
---@param crc_ok boolean|nil -- true if the CRC has already been verified, such as by ArduPilot's mavlink:receive_chan(), so need not be checked again
---@return table|nil -- a table representing the contents of the message, or nill if decode failed
function mavlink_msgs.decode(message, msg_map, wide_sysid, crc_ok)
  local result, payload_ofs = mavlink_msgs.decode_header(message, wide_sysid)
  if not result then return nil end
  local message_map = require("MAVLink/mavlink_msg_" .. msg_map[result.msgid])
  if not message_map then
    -- we don't know how to decode this message, bail on it
    return nil
  end

  -- If we have a crc extra for this message then check it
  -- This ensures compatibility with message definitions generated before the crc check was added
  -- With crc_ok the check is skipped, so a message whose definition here differs from the
  -- sender's is decoded with the wrong layout rather than rejected; these modules must then
  -- be generated from the same definitions as the code that verified the CRC
  if message_map.crc_extra and crc_ok ~= true then
    -- crc of payload and header values
    local crc_buffer
    if result.protocol_version == 2 then
      if payload_ofs == 13 then
        -- older firmware: structure matches the wire header directly
        crc_buffer = string.sub(message, 4, 12 + result.payload_length)
      else
        -- reconstruct the wire header; the structure holds a 4 byte sysid
        -- but the wire form is 1 byte unless MAVLINK_IFLAG_SYSID32 is set
        crc_buffer = string.sub(message, 4, 7)
        if (result.incompat_flags & 0x02) ~= 0 then
          crc_buffer = crc_buffer .. string.sub(message, 8, 11)
        else
          crc_buffer = crc_buffer .. string.sub(message, 8, 8)
        end
        crc_buffer = crc_buffer .. string.sub(message, 12, 15)
        if (result.incompat_flags & 0x04) ~= 0 then
          -- TARGET32 always carries all four target bytes.
          crc_buffer = crc_buffer .. string.sub(message, #message - 3, #message)
        end
        crc_buffer = crc_buffer .. string.sub(message, payload_ofs, payload_ofs - 1 + result.payload_length)
      end

    else
      -- V1 does not include all fields on the wire
      crc_buffer = string.char(result.payload_length)
      crc_buffer = crc_buffer .. string.char(result.seq)
      crc_buffer = crc_buffer .. string.char(result.sysid)
      crc_buffer = crc_buffer .. string.char(result.compid)
      crc_buffer = crc_buffer .. string.char(result.msgid)
      if result.payload_length > 0 then
        crc_buffer = crc_buffer .. string.sub(message, payload_ofs, payload_ofs - 1 + result.payload_length)
      end

    end

    local crc = mavlink_msgs.generateCRC(crc_buffer .. string.char(message_map.crc_extra))

    if crc ~= result.checksum then
      -- crc failed
      return nil
    end
  end

  -- map all the fields out
  local offset = payload_ofs
  for _,v in ipairs(message_map.fields) do
    if v[3] then
      result[v[1]] = {}
      for j=1,v[3] do
        result[v[1]][j], offset = string.unpack(v[2], message, offset)
      end
    else
      result[v[1]], offset = string.unpack(v[2], message, offset)
      if string.sub(v[2],2,2) == 'c' then
        -- Got string, unpack includes 0 values to the set length
        -- this is annoying, so remove them
        result[v[1]] = string.gsub(result[v[1]], string.char(0), "")
      end
    end
  end

  return result
end

---Encode the payload section of a given message
---Extension fields which are not set are sent as zero (an empty string for
---char arrays); any other field which is not set raises an error
---@param msgname string -- name of message to encode
---@param message table -- table containing key value pairs representing the data fields in the message
---@return integer -- message id
---@return string -- encoded payload
function mavlink_msgs.encode(msgname, message)
  local message_map = require("MAVLink/mavlink_msg_" .. msgname)
  if not message_map then
    -- we don't know how to encode this message, bail on it
    error("Unknown MAVLink message " .. msgname)
  end

  local packString = "<"
  local packedTable = {}
  local packedIndex = 1
  for i,v in ipairs(message_map.fields) do
    local value = message[v[1]]
    -- an extension field may be unset, e.g. because it was added after the
    -- script was written
    if value == nil and not (message_map.extensions_start and i > message_map.extensions_start) then
      error("Missing field " .. v[1] .. " in MAVLink message " .. msgname)
    end
    if v[3] then
      packString = (packString .. string.rep(string.sub(v[2], 2), v[3]))
      local array = value or {}
      for j = 1, v[3] do
        packedTable[packedIndex] = array[j]
        if packedTable[packedIndex] == nil then
          packedTable[packedIndex] = 0
        end
        packedIndex = packedIndex + 1
      end
    else
      packString = (packString .. string.sub(v[2], 2))
      if value == nil then
        if string.sub(v[2], 2, 2) == 'c' then
          value = ""
        else
          value = 0
        end
      end
      packedTable[packedIndex] = value
      packedIndex = packedIndex + 1
    end
  end
  return message_map.id, string.pack(packString, table.unpack(packedTable))
end

return mavlink_msgs
