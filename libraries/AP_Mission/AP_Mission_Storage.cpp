#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED
#include "AP_Mission.h"
#if AP_MISSION_PAGED_STORAGE
#include "AP_Mission_FilePageIO.h"
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;
#endif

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
    return !blocked() && index < capacity() && be->read(4U + index * sizeof(record), &record, sizeof(record));
}

bool AP_Mission_Storage::write(uint32_t index, const Record &record)
{
    return !blocked() && index < capacity() && be->write(4U + index * sizeof(record), &record, sizeof(record));
}

bool AP_Mission_Storage::read_version(uint32_t &version) const
{
    return !blocked() && be->read(0, &version, sizeof(version));
}

bool AP_Mission_Storage::set_version(uint32_t version)
{
    if (blocked() || !be->write(0, &version, sizeof(version))) {
        return false;
    }
#if AP_MISSION_PAGED_STORAGE
    if (paged != nullptr) {
        return be->flush();
    }
#endif
    return true;
}

#if AP_SDCARD_STORAGE_ENABLED
bool AP_Mission_Storage::attach_file(const char *path, uint16_t kb, uint16_t count)
{
#if AP_MISSION_ATOMIC_UPLOAD
    on_sd = true;
#endif
    if (kb <= AP_MISSION_PAGED_MIN_KB) {
        return storage.attach_file(path, kb);
    }
#if AP_MISSION_PAGED_STORAGE
    // MIS_TOTAL is still signed 16-bit. Reject larger settings instead
    // of silently truncating the advertised record count.
    if (kb > AP_MISSION_PAGED_MAX_KB) {
        return false;
    }
    auto *io = NEW_NOTHROW AP_Mission_FilePageIO;
    if (io == nullptr) {
        return false;
    }
    // A missing file cannot be rebuilt from the internal area if the
    // saved count exceeds its capacity. Avoid creating an empty substitute.
    const uint32_t size = uint32_t(kb) * 1024U;
    if (!io->open(path, count <= capacity()) || !prepare_file(*io, size, count)) {
        delete io;
        return false;
    }
    auto *file = NEW_NOTHROW AP_Mission_FileBackend(*io, size, AP_MISSION_CACHE_PAGES, AP_MISSION_PAGED_SERVICE_INLINE);
    if (file == nullptr || !file->init()) {
        delete file;
        delete io;
        return false;
    }
    page_io = io;
    paged = file;
    be = file;
#if AP_MISSION_EXTENSIONS_ENABLED
    table.use(*be);
#endif // AP_MISSION_EXTENSIONS_ENABLED
    hal.scheduler->register_io_process(FUNCTOR_BIND_MEMBER(&AP_Mission_Storage::io_service, void));
    return true;
#else
    return false;
#endif
}
#endif

#if AP_MISSION_PAGED_STORAGE
bool AP_Mission_Storage::prepare_file(AP_Mission_FilePageIO &io, uint32_t size, uint16_t count)
{
    const int32_t length = io.length();
    const uint32_t required = 4U + uint32_t(count) * sizeof(Record);
    if (length < 0 || required > size) {
        return false;
    }
    // Never fill in missing commands with zeroes after a truncated write.
    if (length > 0) {
        uint32_t version;
        if (uint32_t(length) < required || !io.read(0, &version, sizeof(version)) ||
            (version != AP_MISSION_EEPROM_VERSION
#if AP_MISSION_ATOMIC_UPLOAD
             && !committed(version) && !pending(version)
#endif
            )) {
            return false;
        }
    } else if (required > storage.size()) {
        return false;
    }
    if (uint32_t(length) >= size) {
        return true;
    }
    // a new file starts with the internal area, as attach_file does for small files
    return io.extend(size, length == 0 ? &internal : nullptr);
}

// IO thread: write back changes and report cache statistics once a burst of
// activity has finished
void AP_Mission_Storage::io_service()
{
    if (paged == nullptr) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    paged->service(now_ms);
#if AP_MISSION_ATOMIC_UPLOAD
    install_step();
#endif // AP_MISSION_ATOMIC_UPLOAD

    if (paged->io_failed() != failed_reported) {
        failed_reported = paged->io_failed();
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission storage %s", failed_reported ? "failed" : "OK");
    }

    const auto &st = paged->stats();
    if (st.misses != reported_misses) {
        reported_misses = st.misses;
        last_change_ms = now_ms;
    } else if (last_change_ms != 0 && now_ms - last_change_ms > 2000U) {
        last_change_ms = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "MsnPg h%u m%u ra%u to%u mx%uus", unsigned(st.hits), unsigned(st.misses), unsigned(st.readaheads), unsigned(st.timeouts), unsigned(st.max_wait_us));
    }
}
#endif // AP_MISSION_PAGED_STORAGE

#endif // AP_MISSION_ENABLED
