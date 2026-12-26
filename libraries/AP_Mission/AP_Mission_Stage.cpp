#include "AP_Mission_Stage.h"

#if AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <string.h>

using Table = AP_Mission_Table;

bool AP_Mission_Stage::invalidate(AP_Mission_PageIO &io, uint32_t area_size)
{
    const uint8_t blank[HEADER_SIZE] {};
    return io.write(area_size, blank, sizeof(blank)) && io.sync();
}

bool AP_Mission_Stage::begin()
{
    _next = 1;
    _entries = 0;
    _record_crc = 0;
    _slot_crc = 0;
    _record_len = 0;
    _slot_len = 0;
    _failed = false;
    _open = invalidate(_io, _area);
    return _open;
}

uint16_t AP_Mission_Stage::header_crc(const Header &h)
{
    return crc16_ccitt(reinterpret_cast<const uint8_t *>(&h), offsetof(Header, crc), 0xFFFF);
}

bool AP_Mission_Stage::flush_records()
{
    if (_record_len == 0) {
        return true;
    }
    // the buffer ends at the item after the last one added
    const uint32_t end = record_offset(_next);
    const bool ok = _io.write(end - _record_len, _records, _record_len);
    _record_len = 0;
    return ok;
}

bool AP_Mission_Stage::flush_slots()
{
    if (_slot_len == 0) {
        return true;
    }
    // slots _entries - _slot_len .. _entries - 1 are in the buffer
    const uint32_t bytes = uint32_t(_slot_len) * Table::ENTRY_SIZE;
    const uint32_t address = slot_offset(_area, _entries - 1);
    const bool ok = _io.write(address, _slots + sizeof(_slots) - bytes, bytes);
    _slot_len = 0;
    return ok;
}

bool AP_Mission_Stage::add(uint16_t index, const uint8_t *record, const uint8_t *params, uint8_t blocks, uint32_t altitude_bits)
{
    if (!_open || _failed || index != _next || index > Table::MAX_ITEM || blocks > Table::MAX_BLOCKS) {
        return false;
    }
    const uint32_t slots = blocks + unsigned(altitude_bits != 0);
    const uint32_t entries = _entries + slots;
    // both fronts are checked before anything is written
    if (entries > UINT16_MAX || record_offset(index + 1U) + reserved(entries) > _area) {
        return false;
    }
    if (uint32_t(_record_len) + Table::RECORD_BYTES > BUFFER_SIZE && !flush_records()) {
        _failed = true;
        return false;
    }
    memcpy(_records + _record_len, record, Table::RECORD_BYTES);
    _record_len += Table::RECORD_BYTES;
    _record_crc = crc_crc32(_record_crc, record, Table::RECORD_BYTES);

    for (uint8_t block = 0; block < slots; block++) {
        if (_slot_len == ENTRIES_PER_BUFFER && !flush_slots()) {
            _failed = true;
            return false;
        }
        uint8_t entry[Table::ENTRY_SIZE];
        if (block == blocks) {
            Table::pack_altitude(entry, index, record, params, blocks, altitude_bits);
        } else {
            Table::pack_entry(entry, index, block, record, params);
        }
        _slot_len++;
        _entries++;
        memcpy(_slots + sizeof(_slots) - _slot_len * Table::ENTRY_SIZE, entry, sizeof(entry));
        _slot_crc = crc_crc32(_slot_crc, entry, sizeof(entry));
    }
    _next++;
    return true;
}

void AP_Mission_Stage::summarise(Summary &s, uint32_t area_size, uint16_t count, uint16_t extensions, uint16_t flags,
                                 uint32_t record_crc, uint32_t slot_crc, const uint8_t *trailer)
{
    s.area_size = area_size;
    s.count = count;
    s.extensions = extensions;
    s.flags = flags;
    s.record_crc = record_crc;
    s.slot_crc = slot_crc;
    memcpy(s.trailer, trailer, sizeof(s.trailer));
}

bool AP_Mission_Stage::finish_begin(uint16_t count, uint16_t flags)
{
    // flushing records in the wrong place would hide a missing item
    if (!_open || _failed || count == 0 || _next != count || (flags & ~FLAGS_KNOWN) != 0) {
        return false;
    }
    memset(_trailer, 0, sizeof(_trailer));
    if (_entries != 0) {
        Table::pack_trailer(_trailer, _entries);
    }
    _count = count;
    _flags = flags;
    _finish = Finish::RECORDS;
    _open = false;
    return true;
}

AP_Mission_Stage::Progress AP_Mission_Stage::finish_step()
{
    bool ok = true;
    switch (_finish) {
    case Finish::RECORDS:
        ok = flush_records();
        _finish = Finish::SLOTS;
        break;
    case Finish::SLOTS:
        ok = flush_slots();
        _finish = Finish::TRAILER;
        break;
    case Finish::TRAILER:
        // with no extensions the area end is cleared only if records leave room
        if (has_trailer(_area, _count, _entries)) {
            ok = _io.write(_area - Table::TRAILER_SIZE, _trailer, sizeof(_trailer));
        } else {
            memset(_trailer, 0, sizeof(_trailer));
        }
        _finish = Finish::SYNC;
        break;
    case Finish::SYNC:
        ok = _io.sync();
        _finish = Finish::HEADER;
        break;
    case Finish::HEADER: {
        Summary s;
        summarise(s, _area, _count, _entries, _flags, _record_crc, _slot_crc, _trailer);
        Header h {};
        h.magic = MAGIC;
        h.format = FORMAT;
        h.flags = _flags;
        h.area_size = _area;
        h.count = _count;
        h.extensions = _entries;
        h.image_crc = crc_crc32(0, reinterpret_cast<const uint8_t *>(&s), sizeof(s));
        h.crc = header_crc(h);
        ok = _io.write(_area, &h, sizeof(h));
        _finish = Finish::SYNC_HEADER;
        break;
    }
    case Finish::SYNC_HEADER:
        ok = _io.sync();
        _finish = Finish::DONE;
        break;
    case Finish::DONE:
        return Progress::DONE;
    }
    if (!ok) {
        _failed = true;
        return Progress::FAILED;
    }
    return _finish == Finish::DONE ? Progress::DONE : Progress::WORKING;
}

bool AP_Mission_Stage::finish(uint16_t count, uint16_t flags)
{
    if (!finish_begin(count, flags)) {
        return false;
    }
    Progress progress;
    do {
        progress = finish_step();
    } while (progress == Progress::WORKING);
    if (progress != Progress::DONE) {
        return false;
    }
    // read back what the card holds before anything depends on it
    Info info;
    return check(_io, _area, info) == Status::VALID && info.count == count && info.extensions == _entries;
}

// Read the image in the order the writer's CRCs were taken.
AP_Mission_Stage::Status AP_Mission_Stage::Verify::step()
{
    uint8_t buffer[BUFFER_SIZE];
    switch (_phase) {
    case Phase::HEADER: {
        Header h;
        if (!_io.read(_area, &h, sizeof(h))) {
            return Status::IO_ERROR;
        }
        if (h.magic != MAGIC) {
            return Status::NONE;
        }
        if (h.crc != header_crc(h) || h.format != FORMAT || h.area_size != _area || (h.flags & ~FLAGS_KNOWN) != 0 ||
            h.count == 0 || uint32_t(h.count) > Table::MAX_ITEM + 1U ||
            record_offset(h.count) + reserved(h.extensions) > _area) {
            return Status::INVALID;
        }
        _info.count = h.count;
        _info.extensions = h.extensions;
        _info.flags = h.flags;
        _image_crc = h.image_crc;
        _record_crc = 0;
        _slot_crc = 0;
        _pos = 0;
        _phase = Phase::RECORDS;
        return Status::WORKING;
    }
    case Phase::RECORDS: {
        const uint32_t bytes = uint32_t(_info.count - 1U) * Table::RECORD_BYTES;
        if (_pos >= bytes) {
            _pos = 0;
            _phase = Phase::SLOTS;
            return Status::WORKING;
        }
        const uint32_t n = MIN(bytes - _pos, BUFFER_SIZE);
        if (!_io.read(record_offset(1) + _pos, buffer, n)) {
            return Status::IO_ERROR;
        }
        _record_crc = crc_crc32(_record_crc, buffer, n);
        _pos += n;
        return Status::WORKING;
    }
    case Phase::SLOTS: {
        if (_pos >= _info.extensions) {
            _phase = Phase::TRAILER;
            return Status::WORKING;
        }
        const uint32_t n = MIN(uint32_t(_info.extensions) - _pos, ENTRIES_PER_BUFFER);
        // slots _pos .. _pos + n - 1, the highest slot at the lowest address
        if (!_io.read(slot_offset(_area, _pos + n - 1), buffer, n * Table::ENTRY_SIZE)) {
            return Status::IO_ERROR;
        }
        for (uint32_t i = n; i > 0; i--) {
            _slot_crc = crc_crc32(_slot_crc, buffer + (i - 1) * Table::ENTRY_SIZE, Table::ENTRY_SIZE);
        }
        _pos += n;
        return Status::WORKING;
    }
    case Phase::TRAILER:
        break;
    }
    uint8_t trailer[Table::TRAILER_SIZE] {};
    if (has_trailer(_area, _info.count, _info.extensions) && !_io.read(_area - Table::TRAILER_SIZE, trailer, sizeof(trailer))) {
        return Status::IO_ERROR;
    }
    Summary s;
    summarise(s, _area, _info.count, _info.extensions, _info.flags, _record_crc, _slot_crc, trailer);
    return crc_crc32(0, reinterpret_cast<const uint8_t *>(&s), sizeof(s)) == _image_crc ? Status::VALID : Status::INVALID;
}

AP_Mission_Stage::Status AP_Mission_Stage::check(AP_Mission_PageIO &io, uint32_t area_size, Info &info)
{
    Verify verify(io, area_size);
    Status status;
    do {
        status = verify.step();
    } while (status == Status::WORKING);
    if (status == Status::VALID) {
        info = verify.info();
    }
    return status;
}

AP_Mission_Stage::Install::Status AP_Mission_Stage::Install::copy(uint32_t start, uint32_t length, Phase next)
{
    if (_pos >= length) {
        _pos = 0;
        _phase = next;
        return Status::WORKING;
    }
    uint8_t buffer[BUFFER_SIZE];
    const uint32_t n = MIN(length - _pos, BUFFER_SIZE);
    if (!_stage.read(start + _pos, buffer, n) || !_target.write(start + _pos, buffer, n)) {
        return fail();
    }
    _pos += n;
    return Status::WORKING;
}

void AP_Mission_Stage::Install::count_saved(bool ok)
{
    if (_phase == Phase::COUNT) {
        _phase = ok ? Phase::COMPAT : Phase::FAILED;
    }
}

AP_Mission_Stage::Install::Status AP_Mission_Stage::Install::step()
{
    const uint32_t area = _target.size();
    const uint32_t tag = uint32_t(PENDING_TAG) << 16;
    if (_phase != Phase::FAILED) {
        _last = _phase;
    }
    switch (_phase) {
    case Phase::FINISH:
        if (_finishing == nullptr) {
            _phase = Phase::VERIFY;
            return Status::WORKING;
        }
        switch (_finishing->finish_step()) {
        case Progress::WORKING:
            return Status::WORKING;
        case Progress::DONE:
            _phase = Phase::VERIFY;
            return Status::WORKING;
        case Progress::FAILED:
            break;
        }
        return fail();
    case Phase::VERIFY:
        switch (_verify.step()) {
        case AP_Mission_Stage::Status::WORKING:
            return Status::WORKING;
        case AP_Mission_Stage::Status::VALID:
            _committed = (_verify.info().flags & FLAG_GATE) ? _gate : _normal;
            _phase = _committed != 0 ? Phase::MARK : Phase::FAILED;
            return _committed != 0 ? Status::WORKING : Status::FAILED;
        default:
            break;
        }
        return fail();
    case Phase::MARK: {
        uint32_t version;
        if (!_target.read(0, &version, sizeof(version))) {
            return fail();
        }
        _current = version & 0xFF00FFFFU;
        if ((version & 0x00FF0000U) == 0) {
            if (version != _normal && (_gate == 0 || version != _gate)) {
                return fail();
            }
            const uint32_t pending = _current | tag;
            if (!_target.write(0, &pending, sizeof(pending)) || !_target.flush()) {
                return fail();
            }
        } else if ((version & 0x00FF0000U) != tag || (_current != _normal && (_gate == 0 || _current != _gate))) {
            return fail();
        }
        _pos = 0;
        _phase = Phase::RECORDS;
        return Status::WORKING;
    }
    case Phase::RECORDS:
        return copy(record_offset(1), uint32_t(_verify.info().count - 1U) * Table::RECORD_BYTES, Phase::TAIL);
    case Phase::TAIL: {
        // the entries and trailer, or the cleared trailer if there are none
        const Info &info = _verify.info();
        _tail = reserved(info.extensions);
        if (info.extensions == 0 && has_trailer(area, info.count, 0)) {
            _tail = Table::TRAILER_SIZE;
        }
        return copy(area - _tail, _tail, Phase::FLUSH);
    }
    case Phase::FLUSH:
        if (!_target.flush()) {
            return fail();
        }
        _phase = Phase::COUNT;
        return Status::WORKING;
    case Phase::COUNT:
        return Status::NEED_COUNT;
    case Phase::COMPAT: {
        // change the compatibility byte while the marker is still set
        const uint32_t next = _committed | tag;
        if (next != (_current | tag) && (!_target.write(0, &next, sizeof(next)) || !_target.flush())) {
            return fail();
        }
        _phase = Phase::CLEAR;
        return Status::WORKING;
    }
    case Phase::CLEAR:
        if (!_target.write(0, &_committed, sizeof(_committed)) || !_target.flush()) {
            return fail();
        }
        _phase = Phase::INVALIDATE;
        return Status::WORKING;
    case Phase::INVALIDATE:
        // the image is used up; failing to say so only leaves a harmless copy
        invalidate(_stage, area);
        _phase = Phase::DONE;
        return Status::DONE;
    case Phase::DONE:
        return Status::DONE;
    case Phase::FAILED:
        break;
    }
    return Status::FAILED;
}

bool AP_Mission_Stage::install(AP_Mission_PageIO &stage, AP_Mission_Backend &target, CountStore &total,
                               uint32_t normal_version, uint32_t gate_version)
{
    Install job(stage, target, normal_version, gate_version);
    for (;;) {
        switch (job.step()) {
        case Install::Status::WORKING:
            break;
        case Install::Status::NEED_COUNT:
            job.count_saved(total.save(job.count()));
            break;
        case Install::Status::DONE:
            return true;
        case Install::Status::FAILED:
            return false;
        }
    }
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD
