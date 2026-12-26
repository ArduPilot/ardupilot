#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_ATOMIC_UPLOAD
#include "AP_Mission.h"
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/crc.h>
#if AP_MISSION_PAGED_STORAGE
#include "AP_Mission_FilePageIO.h"
#endif // AP_MISSION_PAGED_STORAGE
#include <GCS_MAVLink/GCS.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <stdlib.h>
#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL

extern const AP_HAL::HAL& hal;

// Byte two marks pending writes. Legacy firmware rejects an
// unfinished installation. Values 1..252 locate an internal redo journal;
// 253 is a staged SD install (AP_Mission_Stage).
// slot 253 is the staged install marker on SD, so internal journals stop at 252
static constexpr uint8_t STAGED_SLOT = 253;
static constexpr uint8_t IN_PLACE = 254;
static constexpr uint8_t SD_FILE = 255;
static constexpr uint32_t ALIGNMENT = 64;
static constexpr uint32_t FIRST_CMD = 4 + AP_MISSION_EEPROM_COMMAND_SIZE;

bool AP_Mission_Storage::committed(uint32_t version)
{
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    if (version == GATE_VERSION) {
        return true;
    }
#endif
    return version == AP_MISSION_EEPROM_VERSION;
}

// the most an upload may hold: a mission waiting for a re-upload accepts a whole one
uint16_t AP_Mission::upload_max() const
{
#if AP_MISSION_PAGED_STORAGE
    if (!_commands_max && _storage.staged_install_stuck()) {
        return _storage.capacity();
    }
#endif // AP_MISSION_PAGED_STORAGE
    return _commands_max;
}

bool AP_Mission::begin_upload(uint16_t count, bool partial)
{
    WITH_SEMAPHORE(_rsem);
    _install_result = InstallResult::NONE;
    // An install which cannot finish leaves the mission unavailable until it
    // is replaced, which only a whole new mission can do.
    bool replace_only = false;
#if AP_MISSION_PAGED_STORAGE
    replace_only = !_commands_max && _storage.staged_install_stuck();
#endif // AP_MISSION_PAGED_STORAGE
    const uint16_t limit = replace_only ? _storage.capacity() : _commands_max;
    if (upload != nullptr || !limit || count > limit || (replace_only && partial)
#if AP_MISSION_PAGED_STORAGE
        || _storage.staging()
#endif // AP_MISSION_PAGED_STORAGE
        ) {
        return false;
    }
#if AP_MISSION_PAGED_STORAGE
    // A replacement of a paged SD mission streams to a staged file. A
    // partial one copies the items it does not change from the old file.
    // Installing takes the IO thread a while, so only with the vehicle disarmed.
    // A large SD mission is never held in RAM instead.
    if (count >= 1 && _storage.stageable()) {
        if (hal.util->get_soft_armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission upload refused while armed");
            return false;
        }
        if (!_storage.stage_begin()) {
            return false;
        }
        upload_limit = count + unsigned(partial && count < _commands_max);
        upload_size = partial ? count : 0;
        upload_existing = count;
        upload_partial = partial;
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    upload_limit = count + unsigned(partial && count < _commands_max);
    upload = NEW_NOTHROW AP_Mission_Storage::Item[MAX(1U, upload_limit)];
    if (upload == nullptr) {
        return false;
    }
    upload_size = partial ? count : 0;
    for (uint16_t i = 1; i < upload_size; i++) {
        auto &item = upload[i];
        if (!_storage.read(i, item.record) || !_storage.read_extension(i, item.record, item.value, item.precise, item.altitude_bits)) {
            cancel_upload();
            return false;
        }
    }
    return true;
}

bool AP_Mission::stage_cmd(const Mission_Command &cmd)
{
    const uint16_t i = cmd.index;
#if AP_MISSION_PAGED_STORAGE
    if (_storage.staging()) {
        if (hal.util->get_soft_armed()) {
            // armed since the upload began: keep the active mission untouched
            cancel_upload();
            return false;
        }
        if (i >= upload_limit || (upload_partial ? i > upload_size : i != upload_size)) {
            return false;
        }
        if (i != 0) {
            // items before this one which the upload does not change
            const auto record = pack_record(cmd);
            if (!stage_existing(i) ||
                !_storage.stage_item(i, record, cmd.has_extension ? &cmd.extension : nullptr, cmd.wire_altitude_bits())) {
                return false;
            }
        }
        if (i == upload_size) {
            upload_size++;
        }
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    if (!upload || i > upload_size || i >= upload_limit) {
        return false;
    }
    if (i != 0) {
        auto &item = upload[i];
        item.record = pack_record(cmd);
        item.altitude_bits = cmd.wire_altitude_bits();
        item.precise = cmd.has_extension;
        if (item.precise) {
            item.value = cmd.extension;
        }
    }
    if (i == upload_size) {
        upload_size++;
    }
    return true;
}

#if AP_MISSION_PAGED_STORAGE
// copy unchanged items from the mission file up to, not including, index
bool AP_Mission::stage_existing(uint16_t index)
{
    for (uint16_t i = _storage.staged_next(); i < index; i++) {
        AP_Mission_Storage::Record record;
        AP_Mission_Storage::Extension value;
        bool precise;
        uint32_t altitude_bits;
        if (i >= upload_existing || !_storage.read(i, record) ||
            !_storage.read_extension(i, record, value, precise, altitude_bits) ||
            !_storage.stage_item(i, record, precise ? &value : nullptr, altitude_bits)) {
            return false;
        }
    }
    return _storage.staged_next() == index;
}
#endif // AP_MISSION_PAGED_STORAGE

void AP_Mission::cancel_upload()
{
#if AP_MISSION_PAGED_STORAGE
    _storage.stage_cancel();
#endif // AP_MISSION_PAGED_STORAGE
    delete[] upload;
    upload = nullptr;
    upload_size = 0;
}

bool AP_Mission::commit_upload()
{
    WITH_SEMAPHORE(_rsem);
#if AP_MISSION_PAGED_STORAGE
    if (_storage.installing()) {
        return false;
    }
    // the items after a partial update are unchanged
    const bool streamed = _storage.staging();
    if (streamed) {
        if (hal.util->get_soft_armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission upload cancelled: armed");
            cancel_upload();
            return false;
        }
        // the IO thread installs the image: install_finish() reports the end
        if (!stage_existing(upload_size) || !_storage.stage_commit_start(upload_size)) {
            cancel_upload();
            return false;
        }
        _install_upload = true;
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    if (!upload || !_storage.commit(upload, upload_size, _cmd_total)) {
        commit_failed();
        return false;
    }
    _storage.load_extensions(upload_size);
    _index.reset();
    _last_change_time_ms = AP_HAL::millis();
    return true;
}

void AP_Mission::commit_failed()
{
    uint32_t version;
    if (!_storage.read_version(version) || !AP_Mission_Storage::committed(version)) {
        _commands_max = 0;
        _cmd_total.set(0);
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission commit failed, reboot required");
    }
}

bool AP_Mission::install_in_progress() const
{
#if AP_MISSION_PAGED_STORAGE
    return _storage.installing();
#else
    return false;
#endif // AP_MISSION_PAGED_STORAGE
}

#if AP_MISSION_PAGED_STORAGE
// Main thread: collect the result of an install the IO thread is running,
// from an upload or from recovery after a reset.
AP_Mission::InstallResult AP_Mission::install_update()
{
    WITH_SEMAPHORE(_rsem);
    if (!_storage.installing()) {
        return _install_result;
    }
    switch (_storage.install_poll(_cmd_total)) {
    case AP_Mission_Storage::InstallState::NONE:
        return _install_result;
    case AP_Mission_Storage::InstallState::RUNNING:
    case AP_Mission_Storage::InstallState::NEED_COUNT:
        return InstallResult::RUNNING;
    case AP_Mission_Storage::InstallState::FAILED:
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission install failed in step %u", unsigned(_storage.install_failed_phase()));
        if (_install_upload) {
            cancel_upload();
            commit_failed();
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission install incomplete, re-upload required");
        }
        _install_result = InstallResult::FAILED;
        return _install_result;
    case AP_Mission_Storage::InstallState::DONE:
        break;
    }
    _commands_max = _storage.capacity();
#if AP_SDCARD_STORAGE_ENABLED
    _failed_sdcard_storage = false;
#endif // AP_SDCARD_STORAGE_ENABLED
    _storage.load_extensions(_cmd_total);
    _index.reset();
    _last_change_time_ms = AP_HAL::millis();
    if (_install_upload) {
        cancel_upload();
    } else if (option_is_set(Option::CLEAR_ON_BOOT)) {
        // a recovery at boot honours the option before the route is used
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Clearing Mission");
        clear();
    }
    _install_result = InstallResult::DONE;
    return _install_result;
}
#else
AP_Mission::InstallResult AP_Mission::install_update()
{
    return InstallResult::NONE;
}
#endif // AP_MISSION_PAGED_STORAGE

bool AP_Mission_Storage::sync()
{
    return be->flush();
}

uint32_t AP_Mission_Storage::Journal::checksum(const uint8_t *data) const
{
    const uint32_t seed = crc_crc32(0, reinterpret_cast<const uint8_t *>(this), offsetof(Journal, crc));
    return crc_crc32(seed, data, length());
}

// Read back the durable journal before marking the live image pending.
// The caller allocates a full storage-sized buffer for recovery.
bool AP_Mission_Storage::journal_io(uint8_t tag, Journal &header, uint8_t *data, bool save)
{
    const uint32_t pos = tag * ALIGNMENT;
    const uint32_t size = size_bytes();
    const auto valid = [&]() {
        return header.size == size && header.count <= capacity() &&
               header.extensions < MAX(1U, 3U * header.count) && FIRST_CMD + header.length() <= size &&
               uint32_t(header.prefix) + header.suffix <= header.front() &&
               (!on_sd || (!header.prefix && !header.suffix)) &&
               (on_sd || (pos >= FIRST_CMD + header.front() &&
                          pos + sizeof(header) + header.changed() + header.back() <= size - header.back()));
    };
    const Journal expected = header;
    if (on_sd) {
        auto &fs = AP::FS();
        const int file = fs.open(AP_MISSION_SDCARD_FILENAME ".redo", save ? O_RDWR | O_CREAT | O_TRUNC : O_RDONLY);
        if (file < 0) {
            return false;
        }
        const bool ok = (!save || (fs.write(file, &header, sizeof(header)) == sizeof(header) &&
                                   fs.write(file, data, header.length()) == int32_t(header.length()) &&
                                   fs.fsync(file) == 0 && fs.lseek(file, 0, SEEK_SET) == 0)) &&
                        fs.read(file, &header, sizeof(header)) == sizeof(header) && valid() &&
                        (!save || memcmp(&expected, &header, sizeof(header)) == 0) &&
                        fs.read(file, data, header.length()) == int32_t(header.length());
        if (fs.close(file) != 0 || !ok) {
            return false;
        }
    } else {
        const uint32_t start = pos + sizeof(header);
        if (save && (!valid() || !storage.write_block(pos, &header, sizeof(header)) ||
                     (header.changed() && !storage.write_block(start, data + header.prefix, header.changed())) ||
                     (header.back() && !storage.write_block(start + header.changed(), data + header.front(), header.back())) ||
                     !sync())) {
            return false;
        }
        // Reconstruct the complete target, including unchanged records. Its
        // checksum also protects against applying a delta to the wrong base.
        if (start > size || !storage.read_block(&header, pos, sizeof(header)) || !valid() ||
            (save && memcmp(&expected, &header, sizeof(header)) != 0) ||
            (header.front() && !storage.read_block(data, FIRST_CMD, header.front())) ||
            (header.changed() && !storage.read_block(data + header.prefix, start, header.changed())) ||
            (header.back() && !storage.read_block(data + header.front(), start + header.changed(), header.back()))) {
            return false;
        }
    }
    return header.crc == header.checksum(data);
}

// Wait for queued parameter writes to reach storage. Storage which cannot
// report that never confirms, so the caller fails.
static bool storage_persisted(uint32_t timeout_ms)
{
    const uint32_t start_ms = AP_HAL::millis();
    while (!hal.storage->sync()) {
        if (AP_HAL::millis() - start_ms >= timeout_ms) {
            return false;
        }
        hal.scheduler->delay(1);
    }
    return true;
}

// the count is known to be stored: the reload comes from the persistent copy
static bool count_stored(AP_Int16 &total, uint16_t count)
{
    return hal.storage->sync() && total.load() && total.get() == count;
}

static bool save_count(AP_Int16 &total, uint16_t count)
{
    total.set(count);
    total.save_sync(true, false);
    const uint32_t start_ms = AP_HAL::millis();
    while (!count_stored(total, count)) {
        if (AP_HAL::millis() - start_ms >= AP_MISSION_COUNT_PERSIST_MS) {
            return false;
        }
        hal.scheduler->delay(1);
    }
    return true;
}

bool AP_Mission_Storage::publish(const Journal &header, const uint8_t *data, AP_Int16 &total)
{
    if ((header.changed() && !tail_write(size_bytes() - FIRST_CMD - header.prefix,
                                         data + header.prefix, header.changed())) ||
        (header.back() && !tail_write(header.back(), data + header.front(), header.back())) ||
        !sync() || !save_count(total, header.count)) {
        return false;
    }
    uint32_t target = AP_MISSION_EEPROM_VERSION;
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    // Recovery has the same reconstructed record image as a normal commit.
    for (uint32_t offset = 0; offset < header.front(); offset += sizeof(Record)) {
        Record record;
        memcpy(&record, data + offset, sizeof(record));
        if (record.id() == MAV_CMD_CONDITION_GATE) {
            target = GATE_VERSION;
            break;
        }
    }
    // Change the compatibility byte while the pending byte is still set.
    uint32_t marker;
    if (!read_version(marker) || !pending(marker)) {
        return false;
    }
    const uint32_t next = target | (marker & 0x00FF0000U);
    if (marker != next && (!set_version(next) || !sync())) {
        return false;
    }
#endif
    return set_version(target) && sync();
}

#if AP_MISSION_PAGED_STORAGE
// Start the install job. It runs on the IO thread, which touches only the
// mission file and the staged file. The main thread saves the count when the
// job asks and takes the result, in install_poll().
bool AP_Mission_Storage::install_start(AP_Mission_PageIO &stage, AP_Mission_Stage *finishing)
{
    if (paged == nullptr || job != nullptr) {
        return false;
    }
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    const uint32_t gate = GATE_VERSION;
#else
    const uint32_t gate = 0;
#endif
    // anything cached which has not been written would be overwritten
    if (!paged->flush()) {
        return false;
    }
    auto *file = NEW_NOTHROW AP_Mission_PageBackend(*page_io, size_bytes());
    auto *install = NEW_NOTHROW AP_Mission_Stage::Install(stage, *file, AP_MISSION_EEPROM_VERSION, gate, finishing);
    if (file == nullptr || install == nullptr) {
        delete install;
        delete file;
        return false;
    }
    WITH_SEMAPHORE(job_sem);
    direct = file;
    job = install;
    job_state = InstallState::RUNNING;
    return true;
}

// IO thread
void AP_Mission_Storage::install_step()
{
    WITH_SEMAPHORE(job_sem);
    if (job == nullptr || job_state != InstallState::RUNNING) {
        return;
    }
    const uint32_t start_us = AP_HAL::micros();
    // a few ms at a time, and a step count which also ends the loop on a clock which stands still
    for (uint8_t steps = 0; steps < 200 && AP_HAL::micros() - start_us < AP_MISSION_INSTALL_SLICE_US; steps++) {
        switch (job->step()) {
        case AP_Mission_Stage::Install::Status::WORKING:
            continue;
        case AP_Mission_Stage::Install::Status::NEED_COUNT:
            job_state = InstallState::NEED_COUNT;
            return;
        case AP_Mission_Stage::Install::Status::DONE:
            job_state = InstallState::DONE;
            return;
        case AP_Mission_Stage::Install::Status::FAILED:
            job_state = InstallState::FAILED;
            return;
        }
    }
}

// main thread
AP_Mission_Storage::InstallState AP_Mission_Storage::install_poll(AP_Int16 &total)
{
    uint16_t count = 0;
    {
        WITH_SEMAPHORE(job_sem);
        if (job == nullptr) {
            return InstallState::NONE;
        }
        if (job_state == InstallState::NEED_COUNT) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
            // test fault: the install stalls this long before its count is saved
            static uint32_t stall_start_ms;
            const char *stall = getenv("SITL_MISSION_INSTALL_STALL_MS");
            if (stall != nullptr) {
                if (stall_start_ms == 0) {
                    stall_start_ms = AP_HAL::millis();
                }
                if (AP_HAL::millis() - stall_start_ms < strtoul(stall, nullptr, 10)) {
                    return InstallState::RUNNING;
                }
                stall_start_ms = 0;
            }
#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
            count = job->count();
        } else if (job_state == InstallState::RUNNING) {
            return InstallState::RUNNING;
        }
    }
    if (count != 0) {
        // The IO thread waits for the answer. The write is queued by the
        // storage thread, so poll until it is confirmed stored or time runs out.
        const uint32_t now_ms = AP_HAL::millis();
        if (!count_started) {
            total.set(count);
            total.save_sync(true, false);
            count_started = true;
            count_start_ms = now_ms;
        }
        const bool stored = count_stored(total, count);
        if (!stored && now_ms - count_start_ms < AP_MISSION_COUNT_PERSIST_MS) {
            return InstallState::RUNNING;
        }
        count_started = false;
        WITH_SEMAPHORE(job_sem);
        job->count_saved(stored);
        job_state = InstallState::RUNNING;
        return InstallState::RUNNING;
    }
    // finished: the file was changed behind the cache
    WITH_SEMAPHORE(job_sem);
    const InstallState result = job_state;
    const bool ok = result == InstallState::DONE;
    failed_phase = job->phase();
    if (!paged->discard() && ok) {
        job_state = InstallState::FAILED;
        failed_phase = 100;
    }
    delete job;
    delete direct;
    job = nullptr;
    direct = nullptr;
    if (stager == nullptr) {
        delete stage_io;
        stage_io = nullptr;
    }
    return job_state;
}

// a staged install is pending with no job running: nothing will finish it
bool AP_Mission_Storage::staged_install_stuck() const
{
    uint32_t version;
    return paged != nullptr && on_sd && job == nullptr && read_version(version) && pending(version) &&
           uint8_t(version >> 16) == STAGED_SLOT;
}

bool AP_Mission_Storage::stage_begin()
{
    if (paged == nullptr || !on_sd || stager != nullptr) {
        return false;
    }
    auto *io = NEW_NOTHROW AP_Mission_FilePageIO;
    if (io == nullptr || !io->open(AP_MISSION_SDCARD_FILENAME ".new", true)) {
        delete io;
        return false;
    }
    auto *stage = NEW_NOTHROW AP_Mission_Stage(*io, size_bytes());
    if (stage == nullptr || !stage->begin()) {
        delete stage;
        delete io;
        return false;
    }
    stage_io = io;
    stager = stage;
    stage_flags = 0;
    return true;
}

bool AP_Mission_Storage::stage_item(uint16_t index, const Record &record, const Extension *extension, uint32_t altitude_bits)
{
    if (stager == nullptr || (extension != nullptr && !extension->valid(record.id(), EXTENSION_VERSION))) {
        return false;
    }
    if (record.id() == MAV_CMD_CONDITION_GATE) {
        stage_flags |= AP_Mission_Stage::FLAG_GATE;
    }
    const uint8_t blocks = extension != nullptr ? extension->required_blocks(record.id()) : 0;
    return stager->add(index, record.bytes, reinterpret_cast<const uint8_t *>(extension), blocks, altitude_bits);
}

bool AP_Mission_Storage::stage_commit_start(uint16_t count)
{
    if (stager == nullptr || job != nullptr || !stager->finish_begin(count, stage_flags)) {
        return false;
    }
    return install_start(*stage_io, stager);
}

void AP_Mission_Storage::stage_cancel()
{
    if (job != nullptr) {
        // the job is using them
        return;
    }
    delete stager;
    delete stage_io;
    stager = nullptr;
    stage_io = nullptr;
}
#endif // AP_MISSION_PAGED_STORAGE

bool AP_Mission_Storage::recover(AP_Int16 &total)
{
    uint32_t version;
    if (!read_version(version)) {
        return false;
    }
    if (!pending(version)) {
        return true;
    }
    const uint8_t tag = version >> 16;
#if AP_MISSION_PAGED_STORAGE
    if (tag == STAGED_SLOT && on_sd) {
        // A staged install is repeated from its image on the IO thread, with
        // the mission unavailable meanwhile. With no valid image it stays
        // unavailable and pending: no older copy is brought back.
        auto *io = NEW_NOTHROW AP_Mission_FilePageIO;
        if (io != nullptr && on_sd && io->open(AP_MISSION_SDCARD_FILENAME ".new", false)) {
            stage_io = io;
            if (install_start(*io, nullptr)) {
                return false;
            }
            stage_io = nullptr;
        }
        delete io;
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission install incomplete, re-upload required");
        return false;
    }
#endif // AP_MISSION_PAGED_STORAGE
    if (tag == IN_PLACE && !on_sd) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission interrupted, re-upload required");
        return save_count(total, 0) && set_version(AP_MISSION_EEPROM_VERSION) && sync();
    }
    if ((tag == SD_FILE) != on_sd) {
        return false;
    }
    Journal header {};
    auto *data = NEW_NOTHROW uint8_t[size_bytes()];
    const bool ok = data && journal_io(tag, header, data, false) && publish(header, data, total);
    delete[] data;
    return ok;
}

bool AP_Mission_Storage::commit(const Item *items, uint16_t count, AP_Int16 &total)
{
    Journal header {count, 0, size_bytes(), 0, 0, 0};
    uint32_t entries = 0;
    for (uint16_t i = 1; i < count; i++) {
        entries += unsigned(items[i].altitude_bits != 0);
        if (items[i].precise) {
            if (!items[i].value.valid(items[i].record.id(), EXTENSION_VERSION)) {
                return false;
            }
            entries += items[i].value.required_blocks(items[i].record.id());
        }
    }
    if (entries > UINT16_MAX) {
        return false;
    }
    header.extensions = entries;
    if (FIRST_CMD + header.length() > header.size) {
        return false;
    }
    auto *data = NEW_NOTHROW uint8_t[MAX(1U, header.length())];
    if (!data) {
        return false;
    }
    uint32_t slot_count = 0;
    for (uint16_t i = 1; i < count; i++) {
        memcpy(data + (i - 1U) * sizeof(Record), &items[i].record, sizeof(Record));
        const uint8_t blocks = items[i].precise ? items[i].value.required_blocks(items[i].record.id()) : 0;
        const uint8_t slots = blocks + unsigned(items[i].altitude_bits != 0);
        for (uint8_t block = 0; block < slots; block++) {
            const uint32_t offset = header.length() - AP_Mission_Table::TRAILER_SIZE -
                                    (slot_count + 1U) * AP_Mission_Table::ENTRY_SIZE;
            const auto *params = reinterpret_cast<const uint8_t *>(&items[i].value);
            if (block == blocks) {
                AP_Mission_Table::pack_altitude(data + offset, i, items[i].record.bytes, params, blocks, items[i].altitude_bits);
            } else {
                AP_Mission_Table::pack_entry(data + offset, i, block, items[i].record.bytes, params);
            }
            slot_count++;
        }
    }
    if (header.back()) {
        // With no entries this clears any trailer an earlier mission left
        uint8_t *trailer = data + header.length() - AP_Mission_Table::TRAILER_SIZE;
        memset(trailer, 0, AP_Mission_Table::TRAILER_SIZE);
        if (header.extensions) {
            AP_Mission_Table::pack_trailer(trailer, header.extensions);
        }
    }
    // Keep the journal outside both generations, including both overlays.
    const uint32_t old_end = 4U + uint32_t(total.get()) * sizeof(Record);
    const uint32_t old_tail = table.reserved_bytes();
    const uint32_t slot = (MAX(old_end, FIRST_CMD + header.front()) + ALIGNMENT - 1) / ALIGNMENT;
    const uint32_t end = header.size - MAX(old_tail, header.back());
    const uint32_t cost = slot * ALIGNMENT + sizeof(header) + header.back();
    if (!on_sd && slot < STAGED_SLOT && cost <= end && cost + header.front() > end) {
        // Only spend time looking for a smaller delta when a full copy
        // would force an in-place update. Preserve whole record boundaries.
        const auto unchanged = [&](uint32_t offset) {
            Record record;
            return storage.read_block(&record, FIRST_CMD + offset, sizeof(record)) &&
                   memcmp(&record, data + offset, sizeof(record)) == 0;
        };
        while (header.changed() && unchanged(header.prefix)) {
            header.prefix += sizeof(Record);
        }
        while (header.changed() && unchanged(header.front() - header.suffix - sizeof(Record))) {
            header.suffix += sizeof(Record);
        }
    }
    header.crc = header.checksum(data);
    const bool fits = slot < STAGED_SLOT && cost + header.changed() <= end;
    const uint8_t tag = on_sd ? SD_FILE : (fits ? slot : IN_PLACE);
    uint32_t version;
    const bool ok = read_version(version) && committed(version) && sync() && storage_persisted(AP_MISSION_COUNT_PERSIST_MS) &&
                    (tag == IN_PLACE || journal_io(tag, header, data, true)) &&
                    set_version(version | (uint32_t(tag) << 16)) && sync() &&
                    (tag != IN_PLACE || save_count(total, 0)) &&
                    publish(header, data, total);
    delete[] data;
    return ok;
}
#endif // AP_MISSION_ENABLED && AP_MISSION_ATOMIC_UPLOAD
