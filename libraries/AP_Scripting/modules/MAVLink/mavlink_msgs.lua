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
---@return table|nil -- nil if the incompat flags are not supported
---@return integer|nil -- offset of the payload in the message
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

-- map the fields of a payload out into result, the payload starting at offset in message
local function unpack_fields(message_map, message, offset, result)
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
end

-- Note that this does not parse the serial data, it parses the MAVLink 2 C structure `mavlink_message_t`
-- This structure is passed in by the ArduPilot bindings as a string
---@param message any -- encoded message
---@param msg_map table -- table containing message objects with keys of the message ID
---@return table|nil -- a table representing the contents of the message, or nill if decode failed
function mavlink_msgs.decode(message, msg_map, wide_sysid)
  local result, payload_ofs = mavlink_msgs.decode_header(message, wide_sysid)
  if not result or not payload_ofs then
    return nil
  end
  local message_map = require("MAVLink/mavlink_msg_" .. msg_map[result.msgid])
  if not message_map then
    -- we don't know how to decode this message, bail on it
    return nil
  end

  -- If we have a crc extra for this message then check it
  -- This ensures compatibility with message definitions generated before the crc check was added
  if message_map.crc_extra then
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
          -- TARGET32 always carries a uint32 target system.
          crc_buffer = crc_buffer .. string.sub(message, #message - 3)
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

  unpack_fields(message_map, message, payload_ofs, result)

  return result
end


---Decode a message from its MAVLink wire frame, as returned by ArduPilot's mavlink:receive_message().
---This is the byte stream format of MAVLink 1 and 2, including the MAVLink 2.1 32 bit system ID and
---target system headers and the signature block, it does not depend on the layout of a C structure.
---The CRC is checked over the frame as received, a message module without a crc_extra is rejected. A signature is passed
---through, not verified.
---The frame header fields (protocol_version, payload_length, incompat_flags, compat_flags, seq, sysid, compid, msgid,
---target_sysid, signature and checksum) are returned in the header sub table, so a payload field of the same name, such as
---seq in MISSION_CURRENT, does not replace one. The generator rejects a message field named header.
---A message module named in msg_map which is not installed raises an error from require().
---A 32 bit target system from the header is returned as header.target_sysid, the payload target_system keeps the byte on the
---wire (255 for a target above 255), so route on header.target_sysid when it is present.
---On a Lua with 32 bit integers a uint64 value above 2^32-1 or an int64 outside the int32 range raises an error, uint64
---values from 2^31 read as negative, a system ID of 0xFFFFFFFF reads as -1, and doubles round to float precision.
---@param frame string -- one complete MAVLink frame
---@param msg_map table -- table containing message names with keys of the message ID
---@return table|nil -- a table representing the contents of the message, or nil if the frame is invalid or the message unknown
function mavlink_msgs.decode_frame(frame, msg_map)
  local magic = string.byte(frame, 1)
  local header = {}
  local header_len
  local sig_len = 0
  if magic == 0xFE then
    if #frame < 8 then
      return nil
    end
    header.protocol_version = 1
    header_len = 6
    header.payload_length, header.seq, header.sysid, header.compid, header.msgid = string.unpack("<BBBBB", frame, 2)
    -- MAVLink 1 has no flags
    header.incompat_flags, header.compat_flags = 0, 0
    if #frame ~= header_len + header.payload_length + 2 then
      return nil
    end
  elseif magic == 0xFD then
    if #frame < 12 then
      return nil
    end
    header.protocol_version = 2
    header.payload_length, header.incompat_flags, header.compat_flags, header.seq = string.unpack("<BBBB", frame, 2)
    local flags = header.incompat_flags
    if (flags & 0xF8) ~= 0 then
      return nil
    end
    -- the system ID is 1 byte unless MAVLINK_IFLAG_SYSID32 is set, with MAVLINK_IFLAG_TARGET32 a 4 byte target follows
    header_len = 10
    if (flags & 0x02) ~= 0 then
      header_len = header_len + 3
    end
    if (flags & 0x04) ~= 0 then
      header_len = header_len + 4
    end
    if (flags & 0x01) ~= 0 then
      sig_len = 13
    end
    if #frame ~= header_len + header.payload_length + 2 + sig_len then
      return nil
    end
    local pos = 6
    if (flags & 0x02) ~= 0 then
      header.sysid, pos = string.unpack("<I4", frame, pos)
    else
      header.sysid, pos = string.unpack("<B", frame, pos)
    end
    header.compid, header.msgid, pos = string.unpack("<BI3", frame, pos)
    if (flags & 0x04) ~= 0 then
      header.target_sysid = string.unpack("<I4", frame, pos)
    end
    if sig_len ~= 0 then
      header.signature = string.sub(frame, -sig_len)
    end
  else
    return nil
  end

  local name = msg_map[header.msgid]
  if not name then
    return nil
  end
  local message_map = require("MAVLink/mavlink_msg_" .. name)
  if not message_map then
    -- we don't know how to decode this message, bail on it
    return nil
  end
  if message_map.id ~= header.msgid then
    -- msg_map names a module for a different message, which could share the crc extra
    return nil
  end

  local payload_end = header_len + header.payload_length
  header.checksum = string.unpack("<I2", frame, payload_end + 1)

  -- a frame can't be checked without the crc extra for its message
  if not message_map.crc_extra then
    return nil
  end
  -- the CRC covers everything after the magic byte up to the checksum, and the crc extra
  local crc_buffer = string.sub(frame, 2, payload_end) .. string.char(message_map.crc_extra)
  if mavlink_msgs.generateCRC(crc_buffer) ~= header.checksum then
    -- crc failed
    return nil
  end

  -- MAVLink 2 drops trailing zero bytes from the payload, put them back
  local payload = string.sub(frame, header_len + 1, payload_end)
  local result = {header = header}
  unpack_fields(message_map, payload .. string.rep("\0", 255 - #payload), 1, result)
  if result.header ~= header then
    -- a message module generated before the generator rejected a field named header
    return nil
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
