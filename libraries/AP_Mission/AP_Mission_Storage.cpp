#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED
#include "AP_Mission.h"

void AP_Mission_Storage::Record::pack(uint16_t command, uint16_t param, const uint8_t *content)
{
    if (command < 256) {
        bytes[0] = command;
        memcpy(bytes + 1, &param, 2);
        memcpy(bytes + 3, content, 12);
        return;
    }
    // Tag 1 selects the updated layouts handled by format_conversion().
    bytes[0] = command == MAV_CMD_NAV_SCRIPT_TIME ||
               command == MAV_CMD_VIDEO_START_CAPTURE || command == MAV_CMD_VIDEO_STOP_CAPTURE;
    memcpy(bytes + 1, &command, 2);
    memcpy(bytes + 3, &param, 2);
    memcpy(bytes + 5, content, 10);
}

// Wide records own bit 1 of Packed_Location_Option_Flags. Never interpret
// it as a default parameter here or accept a missing required p1.
static constexpr uint8_t REQUIRED_P1 = 1U << 1;

void AP_Mission_Storage::Record::pack_location16(uint16_t command, uint16_t param, const uint8_t *location)
{
    bytes[0] = 1;
    memcpy(bytes + 1, &command, 2);
    memcpy(bytes + 3, location, 12);
    bytes[3] &= ~REQUIRED_P1;
    if (param != 0) {
        bytes[3] |= REQUIRED_P1;
    }
}

bool AP_Mission_Storage::Record::needs_extension() const
{
    return bytes[0] == 1 && AP_Mission::cmd_has_location(id()) && (bytes[3] & REQUIRED_P1) != 0;
}

bool AP_Mission_Storage::Record::unpack_location16(uint16_t &param, uint8_t *location, const Extension *extension) const
{
    if (bytes[0] != 1 || id() < 256 || ((bytes[3] & REQUIRED_P1) != 0) != (extension != nullptr)) {
        return false;
    }
    param = 0;
    if (extension != nullptr) {
        if (!isfinite(extension->param1) || extension->param1 < 1 || extension->param1 > UINT16_MAX ||
            extension->param1 > floorf(extension->param1)) {
            return false;
        }
        param = uint16_t(extension->param1);
    }
    memcpy(location, bytes + 3, 12);
    location[0] &= ~REQUIRED_P1;
    return true;
}

bool AP_Mission_Storage::read(uint32_t index, Record &record) const
{
    return index < capacity() && be->read(4U + index * sizeof(record), &record, sizeof(record));
}

bool AP_Mission_Storage::write(uint32_t index, const Record &record, bool wide)
{
    if (wide && !mark_wide()) {
        return false;
    }
    return index < capacity() && be->write(4U + index * sizeof(record), &record, sizeof(record));
}

bool AP_Mission_Storage::read_version(uint32_t &version) const
{
    return be->read(0, &version, sizeof(version));
}

bool AP_Mission_Storage::set_version(uint32_t version)
{
    return be->write(0, &version, sizeof(version));
}

bool AP_Mission_Storage::erase_extensions()
{
#if AP_MISSION_EXTENSIONS_ENABLED
    return table.erase();
#else
    const uint32_t marker = 0;
    const uint32_t size = be->size();
    return size < EXTENSION_TRAILER_SIZE || be->write(size - EXTENSION_TRAILER_SIZE, &marker, sizeof(marker));
#endif // AP_MISSION_EXTENSIONS_ENABLED
}

bool AP_Mission_Storage::wide_marked() const
{
    uint32_t version;
    return read_version(version) && version == WIDE_VERSION;
}

bool AP_Mission_Storage::mark_wide()
{
    uint32_t version;
    if (!read_version(version)) {
        return false;
    }
    if (version == WIDE_VERSION) {
        return true;
    }
    return version == AP_MISSION_EEPROM_VERSION && set_version(WIDE_VERSION);
}

bool AP_Mission_Storage::unmark_wide()
{
    uint32_t version;
    if (!read_version(version)) {
        return false;
    }
    if (version == AP_MISSION_EEPROM_VERSION) {
        return true;
    }
    return version == WIDE_VERSION && set_version(AP_MISSION_EEPROM_VERSION);
}

#if AP_SDCARD_STORAGE_ENABLED
bool AP_Mission_Storage::attach_file(const char *path, uint16_t kb)
{
    return storage.attach_file(path, kb);
}
#endif // AP_SDCARD_STORAGE_ENABLED

#endif // AP_MISSION_ENABLED
