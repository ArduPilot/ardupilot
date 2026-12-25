#pragma once

#include "AP_Mission_Backend.h"
#include "AP_Mission_InternalBackend.h"
#include "AP_Mission_Table.h"
#if AP_MISSION_PAGED_STORAGE
#include "AP_Mission_FileBackend.h"
#include "AP_Mission_Stage.h"
#endif // AP_MISSION_PAGED_STORAGE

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
            case MAV_CMD_DO_MOUNT_CONTROL:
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
        bool valid(uint16_t command, uint16_t version) const;
    };

    struct Record {
        uint8_t bytes[AP_MISSION_EEPROM_COMMAND_SIZE];

        bool extended() const { return bytes[0] <= 1; }
        uint16_t id() const { return extended() ? get16(1) : bytes[0]; }
        uint16_t p1() const { return get16(extended() ? 3 : 1); }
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

    // The IO thread has the mission file during an install: nothing reads or writes it
    bool blocked() const {
#if AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD
        return job != nullptr;
#else
        return false;
#endif // AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD
    }

    uint16_t capacity() const {
        const uint32_t size = be->size();
        return size < 4 ? 0 : (size - 4U) / sizeof(Record);
    }
    bool read_version(uint32_t &version) const;
    bool set_version(uint32_t version);
#if AP_SDCARD_STORAGE_ENABLED
    bool attach_file(const char *path, uint16_t kb, uint16_t count);
#endif
#if AP_MISSION_PAGED_STORAGE
    // IO thread: write back changes and report cache statistics
    void io_service();
#endif // AP_MISSION_PAGED_STORAGE
    bool read(uint32_t index, Record &record) const;
    bool write(uint32_t index, const Record &record);
#if AP_MISSION_EXTENSIONS_ENABLED
#if AP_MISSION_ATOMIC_UPLOAD
    struct Item {
        Record record;
        Extension value;
        bool precise;
        uint32_t altitude_bits;
    };
    bool commit(const Item *items, uint16_t count, AP_Int16 &total);
    bool recover(AP_Int16 &total);
#if AP_MISSION_PAGED_STORAGE

    // Stream a full replacement of a paged SD mission into the staged file.
    // Only one at a time; items must arrive in order from 1.
    // true for a mission which is replaced through a staged image
    bool stageable() const { return paged != nullptr && on_sd; }
    bool staged_install_stuck() const;
    bool stage_begin();
    bool stage_item(uint16_t index, const Record &record, const Extension *extension, uint32_t altitude_bits);
    // Hand the finished image to the IO thread to verify and install; the
    // count includes home. Until install_poll() reports the end the mission
    // file is unavailable.
    bool stage_commit_start(uint16_t count);
    void stage_cancel();
    enum class InstallState : uint8_t { NONE, RUNNING, NEED_COUNT, DONE, FAILED };
    // main thread: save the count when asked and collect the result
    InstallState install_poll(AP_Int16 &total);
    // where the last install job stopped, for a failure report
    uint8_t install_failed_phase() const { return failed_phase; }
    // true from a stream starting until its install ends, or while recovering
    bool staging() const { return stager != nullptr || job != nullptr; }
    // true while the IO thread is changing the mission file
    bool installing() const { return job != nullptr; }
    // the next item the staged image expects
    uint16_t staged_next() const { return stager != nullptr ? stager->next() : 0; }
#else
    bool staging() const { return false; }
    bool installing() const { return false; }
#endif // AP_MISSION_PAGED_STORAGE
    // Only Plane SITL can execute a gate. A legacy reader must not skip it.
    static constexpr uint32_t GATE_VERSION = AP_MISSION_EEPROM_VERSION | (1U << 24);
    static bool committed(uint32_t version);
    static bool pending(uint32_t version) {
        return (version & 0x00FF0000U) && committed(version & 0xFF00FFFFU);
    }
#endif
    void load_extensions(uint16_t count);
    bool read_extension(uint16_t index, const Record &record, Extension &extension, bool &found, uint32_t &altitude_bits) const;
    bool store(uint16_t index, const Record &record, uint16_t count, const Extension *extension, uint32_t altitude_bits);
    void truncate(uint16_t count);

private:
    // Extension codec level: which commands may carry an extension.
    static constexpr uint16_t EXTENSION_VERSION = 6;
    static_assert(sizeof(Extension) == 2 * AP_Mission_Table::BLOCK_BYTES, "extension must fit two blocks");
#if AP_MISSION_ATOMIC_UPLOAD
    struct PACKED Journal {
        uint16_t count;
        uint16_t extensions;
        uint32_t size;
        uint16_t prefix;
        uint16_t suffix;
        uint32_t crc;
        uint32_t changed() const { return front() - prefix - suffix; }
        uint32_t front() const { return count > 1 ? (count - 1U) * sizeof(Record) : 0; }
        uint32_t back() const {
            if (extensions != 0) {
                return AP_Mission_Table::TRAILER_SIZE + extensions * AP_Mission_Table::ENTRY_SIZE;
            }
            return 4U + count * sizeof(Record) + AP_Mission_Table::TRAILER_SIZE <= size ? AP_Mission_Table::TRAILER_SIZE : 0;
        }
        uint32_t length() const { return front() + back(); }
        uint32_t checksum(const uint8_t *data) const;
    };
    bool on_sd;
    bool sync();
    bool journal_io(uint8_t tag, Journal &header, uint8_t *data, bool save);
    bool publish(const Journal &header, const uint8_t *data, AP_Int16 &total);
#endif
    uint32_t size_bytes() const;
    bool tail_write(uint32_t distance, const void *data, uint32_t len);
#endif

private:
    StorageAccess storage{StorageManager::StorageMission};
    AP_Mission_InternalBackend internal{storage};
    // where records and extensions live: internal, or the paged file
    AP_Mission_Backend *be = &internal;
#if AP_MISSION_EXTENSIONS_ENABLED
    AP_Mission_Table table{internal};
#endif // AP_MISSION_EXTENSIONS_ENABLED
#if AP_MISSION_PAGED_STORAGE
    AP_Mission_FileBackend *paged;
    class AP_Mission_FilePageIO *page_io;
    uint32_t reported_misses;
    uint32_t last_change_ms;
    bool failed_reported;
#if AP_MISSION_ATOMIC_UPLOAD
    AP_Mission_Stage *stager;
    class AP_Mission_FilePageIO *stage_io;
    uint16_t stage_flags;
    AP_Mission_Stage::Install *job;
    AP_Mission_PageBackend *direct;
    HAL_Semaphore job_sem;
    InstallState job_state;
    uint8_t failed_phase;
    bool count_started;
    uint32_t count_start_ms;
    bool install_start(AP_Mission_PageIO &stage, AP_Mission_Stage *finishing);
    void install_step();
#endif // AP_MISSION_ATOMIC_UPLOAD
    bool prepare_file(AP_Mission_FilePageIO &io, uint32_t size, uint16_t count);
#endif // AP_MISSION_PAGED_STORAGE
};
