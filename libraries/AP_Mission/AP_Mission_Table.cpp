#include "AP_Mission_Table.h"

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <string.h>

#define TABLE_MAGIC 0x3142544DU  // "MTB1"
#define TABLE_VERSION 1

// a few slots can share an item after an interrupted change
#define LOCATE_LIMIT 4

// prior is the payload of the item's earlier entries, so that a later entry
// is only valid beside the ones it was written with
uint16_t AP_Mission_Table::entry_check(const uint8_t *record, uint16_t item_block, const uint8_t *payload, const uint8_t *prior, uint8_t prior_len)
{
    uint8_t buf[RECORD_BYTES + 2 + BLOCK_BYTES + MAX_BLOCKS * BLOCK_BYTES];
    memcpy(buf, record, RECORD_BYTES);
    memcpy(buf + RECORD_BYTES, &item_block, 2);
    memcpy(buf + RECORD_BYTES + 2, payload, BLOCK_BYTES);
    if (prior_len != 0) {
        memcpy(buf + RECORD_BYTES + 2 + BLOCK_BYTES, prior, prior_len);
    }
    return crc16_ccitt(buf, RECORD_BYTES + 2 + BLOCK_BYTES + prior_len, 0xFFFF);
}

AP_Mission_Table::Entry AP_Mission_Table::make_entry(uint16_t item, uint8_t block, const uint8_t *record, const uint8_t *data)
{
    Entry entry;
    entry.item_block = item | (uint16_t(block) << 15);
    memcpy(entry.payload, data + block * BLOCK_BYTES, BLOCK_BYTES);
    entry.check = entry_check(record, entry.item_block, entry.payload, data, block * BLOCK_BYTES);
    return entry;
}

void AP_Mission_Table::pack_entry(uint8_t *out, uint16_t item, uint8_t block, const uint8_t *record, const uint8_t *data)
{
    const Entry entry = make_entry(item, block, record, data);
    memcpy(out, &entry, sizeof(entry));
}

void AP_Mission_Table::pack_trailer(uint8_t *out, uint16_t entries)
{
    const uint32_t magic = TABLE_MAGIC;
    memcpy(&out[0], &magic, 4);
    memcpy(&out[4], &entries, 2);
    out[6] = TABLE_VERSION;
    out[7] = crc_crc8(out, 7);
}

bool AP_Mission_Table::load(uint32_t records_end)
{
    _entries = 0;
    _records_end = records_end;
    _unreadable = false;
    _stale = false;
    _ordered = true;
    const uint32_t size = area_size();
    if (size < TRAILER_SIZE) {
        return true;
    }
    uint8_t t[TRAILER_SIZE];
    if (!_backend->read(size - TRAILER_SIZE, t, sizeof(t))) {
        // not the same as empty: the entries may still be there
        _unreadable = true;
        return false;
    }
    uint32_t magic;
    uint16_t entries;
    memcpy(&magic, &t[0], 4);
    memcpy(&entries, &t[4], 2);
    if (magic != TABLE_MAGIC || t[6] != TABLE_VERSION || t[7] != crc_crc8(t, 7) || entries == 0) {
        return true;
    }
    if (records_end + TRAILER_SIZE + uint32_t(ENTRY_SIZE) * entries > size) {
        return true;
    }
    _entries = entries;
    // not known without reading every entry
    _stale = true;
    _ordered = false;
    return true;
}

// a changing table must be known: retry the load if the last one failed
bool AP_Mission_Table::ready()
{
    return !_unreadable || load(_records_end);
}

bool AP_Mission_Table::changeable()
{
    if (!ready()) {
        return false;
    }
    uint16_t previous = 0;
    for (uint16_t slot = 0; slot < _entries && !_ordered; slot++) {
        Entry entry;
        if (!read_slot(slot, entry)) {
            return false;
        }
        if (entry.key() < previous) {
            return prune();
        }
        previous = entry.key();
    }
    _ordered = true;
    return true;
}

// A table with no entries is marked by clearing the magic, so that nothing
// is left which could be mistaken for a table later.
bool AP_Mission_Table::write_count(uint16_t entries)
{
    const uint32_t size = area_size();
    if (entries == 0) {
        const uint32_t clear = 0;
        if (!_backend->write(size - TRAILER_SIZE, &clear, sizeof(clear))) {
            return false;
        }
    } else {
        uint8_t t[TRAILER_SIZE];
        pack_trailer(t, entries);
        if (!_backend->write(size - TRAILER_SIZE, t, sizeof(t))) {
            return false;
        }
    }
    _entries = entries;
    return true;
}

bool AP_Mission_Table::lower_bound(uint16_t key, uint16_t &slot) const
{
    uint16_t low = 0;
    uint16_t high = _entries;
    while (low < high) {
        const uint16_t mid = low + (high - low) / 2;
        Entry entry;
        if (!read_slot(mid, entry)) {
            return false;
        }
        if (entry.key() < key) {
            low = mid + 1;
        } else {
            high = mid;
        }
    }
    slot = low;
    return true;
}

bool AP_Mission_Table::locate(uint16_t item, uint16_t &first, uint16_t &count, bool &exact) const
{
    count = 0;
    exact = true;
    if (!lower_bound(2U * item, first)) {
        return false;
    }
    for (uint16_t slot = first; slot < _entries && count < LOCATE_LIMIT; slot++) {
        Entry entry;
        if (!read_slot(slot, entry)) {
            return false;
        }
        if (entry.item() != item) {
            break;
        }
        exact = exact && (count == 0 || entry.block() == 1);
        count++;
    }
    return true;
}

AP_Mission_Table::Result AP_Mission_Table::find(uint16_t item, const uint8_t *record, uint8_t *data, uint8_t &blocks) const
{
    blocks = 0;
    if (_unreadable) {
        return Result::IO_ERROR;
    }
    if (_entries == 0) {
        return Result::ABSENT;
    }
    uint16_t slot;
    if (!lower_bound(2U * item, slot)) {
        return Result::IO_ERROR;
    }
    for (; slot < _entries; slot++) {
        Entry entry;
        if (!read_slot(slot, entry)) {
            return Result::IO_ERROR;
        }
        if (entry.item() != item) {
            break;
        }
        const uint16_t check = entry_check(record, entry.item_block, entry.payload, data, blocks * BLOCK_BYTES);
        if (entry.block() == blocks && blocks < MAX_BLOCKS && entry.check == check) {
            memcpy(data + blocks * BLOCK_BYTES, entry.payload, BLOCK_BYTES);
            blocks++;
        }
        if (blocks == MAX_BLOCKS) {
            break;
        }
    }
    return blocks != 0 ? Result::FOUND : Result::ABSENT;
}

bool AP_Mission_Table::fits(uint16_t item, uint8_t blocks, uint32_t records_end) const
{
    if (_unreadable) {
        return false;
    }
    uint16_t first;
    uint16_t count = 0;
    bool exact;
    if (_entries != 0 && !locate(item, first, count, exact)) {
        return false;
    }
    // entries which are not needed any more stay in their place
    const uint16_t extra = blocks > count ? blocks - count : 0;
    const auto has_room = [&](uint32_t total) {
        return total == 0 ||
               (total <= 0xFFFF && records_end + TRAILER_SIZE + uint32_t(ENTRY_SIZE) * total <= area_size());
    };
    return has_room(uint32_t(_entries) + extra) ||
           (extra != 0 && _entries != 0 && has_room(uint32_t(_entries) + extra - stale_before(first, extra)));
}

uint16_t AP_Mission_Table::stale_before(uint16_t slot, uint16_t limit) const
{
    uint16_t count = 0;
    while (count < limit && count < slot && slot_is_stale(slot - count - 1U)) {
        count++;
    }
    return count;
}

bool AP_Mission_Table::last_item(uint16_t &item) const
{
    Entry entry;
    if (_unreadable || _entries == 0 || !read_slot(_entries - 1U, entry)) {
        return false;
    }
    item = entry.item();
    return true;
}

// Move the later slots down one, then drop the last. The entries a reader
// sees stay in order, with a duplicate until the count is written.
bool AP_Mission_Table::remove_slot(uint16_t slot)
{
    for (uint16_t i = slot; i + 1U < _entries; i++) {
        Entry entry;
        if (!read_slot(i + 1U, entry) || !write_slot(i, entry)) {
            return false;
        }
    }
    return write_count(_entries - 1U);
}

bool AP_Mission_Table::insert_slot(uint16_t slot, const Entry &entry)
{
    if (slot >= _entries) {
        // the new entry is in place before the count includes it
        return write_slot(_entries, entry) && write_count(_entries + 1U);
    }
    // Copy the last entry one slot further and count it, so a duplicate is
    // visible, then move the rest up and fill the gap.
    Entry last;
    if (!read_slot(_entries - 1U, last) || !write_slot(_entries, last)) {
        return false;
    }
    const uint16_t old_entries = _entries;
    if (!write_count(old_entries + 1U)) {
        return false;
    }
    for (uint16_t i = old_entries - 1U; i > slot; i--) {
        Entry moved;
        if (!read_slot(i - 1U, moved) || !write_slot(i, moved)) {
            return false;
        }
    }
    return write_slot(slot, entry);
}

bool AP_Mission_Table::set(uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t records_end)
{
    if (blocks == 0 || blocks > MAX_BLOCKS || item == 0 || item > MAX_ITEM ||
        !changeable() || !fits(item, blocks, records_end)) {
        return false;
    }
    uint16_t first = 0;
    uint16_t count = 0;
    bool exact = true;
    if (_entries != 0) {
        if (!locate(item, first, count, exact)) {
            return false;
        }
    } else {
        first = 0;
    }
    const auto entry_at = [&](uint8_t block) {
        return make_entry(item, block, record, data);
    };
    while (!exact) {
        // left by an interrupted change
        if (!remove_slot(first) || !locate(item, first, count, exact)) {
            return false;
        }
    }
    const uint16_t taken_over = count < blocks ? stale_before(first, blocks - count) : 0;
    first -= taken_over;
    count += taken_over;
    for (uint8_t block = count; block < blocks; block++) {
        if (!insert_slot(first + block, entry_at(block))) {
            return false;
        }
    }
    const uint8_t in_place = MIN(count, blocks);
    for (uint8_t i = 0; i < in_place; i++) {
        // The first block goes first, so that the old second block is not
        // used with it. Slots of an earlier item stay in order if the last
        // block goes first.
        const uint8_t block = taken_over != 0 ? in_place - 1U - i : i;
        if (!write_slot(first + block, entry_at(block))) {
            return false;
        }
    }
    for (uint8_t block = blocks; block < count; block++) {
        // still valid if the blocks before it have not changed
        _stale = true;
        Entry entry;
        if (!read_slot(first + block, entry)) {
            return false;
        }
        if (entry.check == entry_check(record, entry.item_block, entry.payload, data, block * BLOCK_BYTES)) {
            entry.check ^= 0xFFFF;
            if (!write_slot(first + block, entry)) {
                return false;
            }
        }
    }
    return true;
}

bool AP_Mission_Table::discard(uint16_t item, const uint8_t *record)
{
    if (!changeable()) {
        return false;
    }
    uint16_t slot;
    if (!lower_bound(2U * item, slot)) {
        return false;
    }
    for (; slot < _entries; slot++) {
        Entry entry;
        if (!read_slot(slot, entry)) {
            return false;
        }
        if (entry.item() != item) {
            break;
        }
        _stale = true;
        // a second block is not used without the first
        if (entry.block() == 0 && entry.check == entry_check(record, entry.item_block, entry.payload, nullptr, 0)) {
            entry.check ^= 0xFFFF;
            if (!write_slot(slot, entry)) {
                return false;
            }
        }
    }
    return true;
}

bool AP_Mission_Table::read_record(uint16_t item, uint8_t *record) const
{
    return _backend->read(RECORDS_START + uint32_t(item) * RECORD_BYTES, record, RECORD_BYTES);
}

bool AP_Mission_Table::has_record(uint16_t item) const
{
    return RECORDS_START + (uint32_t(item) + 1U) * RECORD_BYTES <= area_size();
}

bool AP_Mission_Table::slot_is_stale(uint16_t slot) const
{
    Entry entry;
    uint8_t record[RECORD_BYTES];
    uint8_t data[MAX_BLOCKS * BLOCK_BYTES];
    uint8_t blocks;
    return read_slot(slot, entry) && has_record(entry.item()) && read_record(entry.item(), record) &&
           find(entry.item(), record, data, blocks) != Result::IO_ERROR && entry.block() >= blocks;
}

bool AP_Mission_Table::prune()
{
    if (!ready()) {
        return false;
    }
    const uint16_t total = _entries;
    uint16_t kept = 0;
    // the item whose record was read, none yet
    uint16_t item = UINT16_MAX;
    uint16_t previous = 0;
    uint8_t blocks = 0;
    uint8_t record[RECORD_BYTES];
    uint8_t data[MAX_BLOCKS * BLOCK_BYTES] {};
    for (uint16_t slot = 0; slot < total; slot++) {
        Entry entry;
        if (!read_slot(slot, entry)) {
            return false;
        }
        if (!has_record(entry.item()) || entry.key() < previous) {
            // what older firmware stored over an entry
            continue;
        }
        if (entry.item() != item) {
            item = entry.item();
            blocks = 0;
            if (!read_record(item, record)) {
                return false;
            }
        }
        if (blocks == MAX_BLOCKS || entry.block() != blocks ||
            entry.check != entry_check(record, entry.item_block, entry.payload, data, blocks * BLOCK_BYTES)) {
            continue;
        }
        memcpy(data + blocks * BLOCK_BYTES, entry.payload, BLOCK_BYTES);
        blocks++;
        previous = entry.key();
        if (kept != slot) {
            // the slots from here are out of order until the last is moved
            if (_entries == total && !write_count(kept)) {
                return false;
            }
            if (!write_slot(kept, entry)) {
                return false;
            }
        }
        kept++;
    }
    if (kept != _entries && !write_count(kept)) {
        return false;
    }
    _stale = false;
    _ordered = true;
    return true;
}

bool AP_Mission_Table::erase()
{
    if (!write_count(0)) {
        return false;
    }
    _stale = false;
    _unreadable = false;
    _ordered = true;
    return true;
}

bool AP_Mission_Table::truncate(uint16_t count)
{
    if (!changeable()) {
        return false;
    }
    if (_entries == 0) {
        return true;
    }
    uint16_t slot;
    if (!lower_bound(2U * count, slot)) {
        return false;
    }
    return slot >= _entries || write_count(slot);
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
