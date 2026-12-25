-- Run by test.Rover.ScriptingMAVLink using ArduPilot's embedded Lua.
assert(string.packsize('j') == 4 and string.packsize('n') == 4)
local mav = require('MAVLink/mavlink_msgs')
local msg_map = {[76]='COMMAND_LONG', [23]='PARAM_SET'}
-- Wire CRC fixtures for all signing/source-width/target flags, independent of the decoder's CRC code.
local checksums = {0x94ce, 0x3662, 0xb1b5, 0x878e, 0xa192, 0x2ef4, 0x468d, 0x9a1d}
-- A MAVLink 2 wire frame as returned by mavlink:receive_message(), with its CRC calculated from the
-- wire bytes and crc_extra.
local function frame_v2(flags, source, target, payload, msgid, crc_extra)
  local wire = string.pack('<BBBB', #payload, flags, 0, 0)
  if flags & 2 ~= 0 then
    wire = wire .. string.pack('<I4', source)
  else
    wire = wire .. string.pack('<B', source)
  end
  wire = wire .. string.pack('<BI3', 11, msgid)
  if flags & 4 ~= 0 then wire = wire .. string.pack('<I4', target) end
  wire = wire .. payload
  local frame = string.char(253) .. wire .. string.pack('<I2', mav.generateCRC(wire .. string.char(crc_extra)))
  if flags & 1 ~= 0 then frame = frame .. string.rep('\1', 13) end
  return frame
end
local function flip(frame, i)
  return frame:sub(1, i - 1) .. string.char(frame:byte(i) ~ 1) .. frame:sub(i + 1)
end
for flags=0,7 do
  local source = flags & 2 ~= 0 and 0xabcdef12 or 42
  local target = flags & 4 ~= 0 and 0xfedcba98 or 7
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300, flags & 4 ~= 0 and 255 or target, 250, 1)
  local frame = frame_v2(flags, source, target, payload, 76, 152)
  -- the CRC in the frame is the fixed value, not just one the decoder agrees with
  assert(string.unpack('<I2', frame, #frame - (flags & 1 ~= 0 and 13 or 0) - 1) == checksums[flags + 1])
  local msg = assert(mav.decode_frame(frame, msg_map))
  assert(msg.header.sysid == source and msg.command == 300)
  assert(msg.header.compid == 11 and msg.confirmation == 1)
  assert(msg.header.target_sysid == nil or msg.header.target_sysid == target)
  assert((msg.header.target_sysid ~= nil) == (flags & 4 ~= 0))
  assert(msg.target_component == 250)
  assert((msg.header.signature ~= nil) == (flags & 1 ~= 0))
  -- unknown incompatibility flags, a bad checksum, a bad payload and bad lengths are rejected
  assert(mav.decode_frame(frame:sub(1, 2) .. string.char(frame:byte(3) | 128) .. frame:sub(4), msg_map) == nil)
  local ck = #frame - (flags & 1 ~= 0 and 13 or 0) - 1
  assert(mav.decode_frame(flip(frame, ck), msg_map) == nil)
  assert(mav.decode_frame(flip(frame, ck - 2), msg_map) == nil)
  assert(mav.decode_frame(frame:sub(1, -2), msg_map) == nil)
  assert(mav.decode_frame(frame .. '\0', msg_map) == nil)
  -- an unknown message is not decoded
  assert(mav.decode_frame(frame, {}) == nil)
end
-- MAVLink 2 drops trailing zero bytes from the payload, decode restores them.
do
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,0)
  local msg = assert(mav.decode_frame(frame_v2(0, 42, 7, payload:sub(1, -2), 76, 152), msg_map))
  assert(msg.confirmation == 0 and msg.target_component == 250 and msg.header.payload_length == #payload - 1)
end
-- MAVLink 1 messages have a different wire header
do
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,1)
  local wire = string.pack('<BBBBB', #payload, 0, 42, 11, 76) .. payload
  local frame = string.char(254) .. wire .. string.pack('<I2', mav.generateCRC(wire .. string.char(152)))
  local msg = assert(mav.decode_frame(frame, msg_map))
  assert(msg.header.protocol_version == 1 and msg.command == 300 and msg.header.sysid == 42)
end
-- Legacy C storage is 291 bytes, regardless of MAVLink wire version.
local legacy_payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,1)
for _, magic in ipairs({253, 254}) do
  local header = string.pack('<I2BBBBBBB', 0, magic, #legacy_payload, 0, 0, 0, 42, 11)
  local data = header .. string.pack('<I3', 76) .. legacy_payload .. string.rep('\0', 264 - #legacy_payload + 15)
  assert(#data == 291)
  local decoded, offset = mav.decode_header(data)
  assert(decoded.sysid == 42 and decoded.compid == 11 and decoded.msgid == 76)
  assert(offset == 13 and decoded.target_sysid == nil)
end
-- PARAM_SET as received by param-lockdown and config_profiles, without the trailing type byte
do
  local payload = string.pack('<fBBc16B', 123.5, 1, 1, 'CRUISE_SPEED', 0):sub(1, -2)
  local msg = assert(mav.decode_frame(frame_v2(0, 42, 1, payload, 23, 168), msg_map))
  assert(msg.param_value == 123.5 and msg.param_id == 'CRUISE_SPEED' and msg.param_type == 0)
end
-- Extension fields a script does not set, e.g. ones added after it was
-- written, are encoded as zero, or as an empty string for char arrays.
-- Any other unset field raises an error naming it.
do
  local id, payload = mav.encode('COMMAND_ACK', {command = 300, result = 4})
  assert(id == 77 and payload == string.pack('<HBBi4BB', 300, 4, 0, 0, 0, 0))
  local ok, err = pcall(mav.encode, 'COMMAND_LONG', {
    target_sytem = 1, target_component = 1, command = 400, confirmation = 0,
    param1 = 1, param2 = 0, param3 = 0, param4 = 0, param5 = 0, param6 = 0, param7 = 0,
  })
  assert(not ok and string.find(err, 'target_system', 1, true), err)
  package.loaded['MAVLink/mavlink_msg_ENCODE_TEST'] = {
    id = 1, crc_extra = 0, extensions_start = 1,
    fields = {{ 'value', '<f' }, { 'name', '<c4' }, { 'data', '<B', 2 }},
  }
  id, payload = mav.encode('ENCODE_TEST', {value = 1.5})
  assert(id == 1 and payload == string.pack('<fc4BB', 1.5, '', 0, 0))
  ok, err = pcall(mav.encode, 'ENCODE_TEST', {})
  assert(not ok and string.find(err, 'value', 1, true), err)
  package.loaded['MAVLink/mavlink_msg_ENCODE_TEST'] = nil
end
print('MAVLink layout and target tests passed')
