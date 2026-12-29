#pragma once

#include "AP_Mission_Backend.h"
#include "AP_Mission_InternalBackend.h"
#include "AP_Mission_Table.h"

// Keep the original header, home record and record stride on internal storage.
class AP_Mission_Storage {
public:
    struct Extension {
        float param1;
        float param3;
        // Keep the first block byte-compatible with loiter overlays.
        float param2;
        float param4;
        static uint8_t blocks(uint16_t command) {
            switch (command) {
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
            case MAV_CMD_DO_MOUNT_CONTROL:
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
            case MAV_CMD_NAV_WAYPOINT:
            case MAV_CMD_NAV_SCRIPT_TIME:
            case MAV_CMD_NAV_ATTITUDE_TIME:
            case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
                return 2;
            default:
                return 1;
            }
        }
        // LAND and TAKEOFF originally held just a magnitude and a reserved
        // zero. A one in the reserved field announces a mode/yaw pair.
        uint8_t required_blocks(uint16_t command) const {
            if ((command == MAV_CMD_NAV_LAND || command == MAV_CMD_NAV_TAKEOFF) && !is_zero(param3)) {
                return 2;
            }
            return blocks(command);
        }
        bool valid(uint16_t command) const;
    };

    struct Record {
        uint8_t bytes[AP_MISSION_EEPROM_COMMAND_SIZE];

        bool extended() const { return bytes[0] <= 1; }
        uint16_t id() const { return extended() ? get16(1) : bytes[0]; }
        uint16_t p1() const { return get16(extended() ? 3 : 1); }
        // true if the record cannot be read without its extension
        bool needs_extension() const;
        void pack(uint16_t command, uint16_t param, const uint8_t *content);
        // A wide location uses the usual 16-bit ID but no inline p1.
        void pack_location16(uint16_t command, uint16_t param, const uint8_t *location);
        bool unpack_location16(uint16_t &param, uint8_t *location, const Extension *extension) const;

    private:
        uint16_t get16(uint8_t offset) const {
            uint16_t value;
            memcpy(&value, bytes + offset, sizeof(value));
            return value;
        }
    };
    static_assert(sizeof(Record) == 15, "legacy mission record changed");

    uint16_t capacity() const {
        const uint32_t size = be->size();
        return size < 4 ? 0 : (size - 4U) / sizeof(Record);
    }
    bool read_version(uint32_t &version) const;
    bool set_version(uint32_t version);

    // Clear the marker of an extension table at the end of the area. A build
    // which does not read extensions does this too, so that another build
    // does not find an old table later.
    bool erase_extensions();

    // an extension table ends with this many bytes, which begin with its marker
    static constexpr uint8_t EXTENSION_TRAILER_SIZE = 8;

    // A mission holding a record with a 16-bit command id and a location
    // carries a different version word. A legacy reader which does not
    // recognise it clears the mission instead of skipping the item.
    static constexpr uint32_t WIDE_VERSION = AP_MISSION_EEPROM_VERSION | (1U << 24);
    static bool committed(uint32_t version, bool wide_supported) {
        return version == AP_MISSION_EEPROM_VERSION || (wide_supported && version == WIDE_VERSION);
    }
    // Set before the first such record is written and cleared once none
    // remain. Both return false if the version word is neither value.
    bool mark_wide();
    bool unmark_wide();
    bool wide_marked() const;
#if AP_SDCARD_STORAGE_ENABLED
    bool attach_file(const char *path, uint16_t kb);
#endif
    bool read(uint32_t index, Record &record) const;
    // wide: the record has a 16-bit id and a location, so the version word is
    // marked before it is written and nothing is written if that fails
    bool write(uint32_t index, const Record &record, bool wide = false);
#if AP_MISSION_EXTENSIONS_ENABLED
    void load_extensions(uint16_t count);
    bool read_extension(uint16_t index, const Record &record, Extension &extension, bool &found) const;
    // Records come before extensions. The extensions of the last items are
    // dropped if a new record needs their space, and a record whose own
    // extension does not fit is stored without it; inexact is then set.
    // replacing_rest: every later record is about to be replaced as well, so
    // their extensions are dropped if this one's needs the space
    bool store(uint16_t index, const Record &record, uint16_t count, const Extension *extension, bool &inexact, bool wide = false, bool replacing_rest = false);
    void truncate(uint16_t count);

private:
    static_assert(EXTENSION_TRAILER_SIZE == AP_Mission_Table::TRAILER_SIZE, "extension trailer changed");
    static_assert(sizeof(Extension) == 2 * AP_Mission_Table::BLOCK_BYTES, "extension must fit two blocks");
    uint32_t size_bytes() const;
    // free space until the item at index can have this many blocks. The
    // extensions of items which are not replaced next are only dropped if
    // dropped is given, which is then set
    bool make_room(uint16_t index, uint8_t blocks, uint32_t records_end, bool replacing_rest, bool *dropped);
    bool tail_write(uint32_t distance, const void *data, uint32_t len);
#endif

private:
    StorageAccess storage{StorageManager::StorageMission};
    AP_Mission_InternalBackend internal{storage};
    // where records and extensions live
    AP_Mission_Backend *be = &internal;
#if AP_MISSION_EXTENSIONS_ENABLED
    // a read retries a trailer which could not be loaded
    mutable AP_Mission_Table table{internal};
#endif // AP_MISSION_EXTENSIONS_ENABLED
};
