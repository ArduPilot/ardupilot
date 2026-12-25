#include "AP_Mission_Table.h"

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED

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
    memcpy(buf + RECORD_BYTES + 2 + BLOCK_BYTES, prior, prior_len);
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

static constexpr uint32_t ALTITUDE_TAG = 0x31544C41U; // "ALT1"

AP_Mission_Table::Entry AP_Mission_Table::make_altitude(uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t altitude_bits)
{
    Entry entry;
    entry.item_block = item | 0x8000U;
    const uint32_t payload[2] = {ALTITUDE_TAG, altitude_bits};
    memcpy(entry.payload, payload, BLOCK_BYTES);
    // Never let a parameter-only reader treat this as the second block.
    entry.check = ~entry_check(record, entry.item_block, entry.payload, data, blocks * BLOCK_BYTES);
    return entry;
}

void AP_Mission_Table::pack_altitude(uint8_t *out, uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t altitude_bits)
{
    const Entry entry = make_altitude(item, record, data, blocks, altitude_bits);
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
    return true;
}

// a changing table must be known: retry the load if the last one failed
bool AP_Mission_Table::ready()
{
    return !_unreadable || load(_records_end);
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

AP_Mission_Table::Result AP_Mission_Table::find(uint16_t item, const uint8_t *record, uint8_t *data, uint8_t &blocks, uint32_t *altitude_bits) const
{
    blocks = 0;
    if (altitude_bits != nullptr) {
        *altitude_bits = 0;
    }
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
        } else if (altitude_bits != nullptr && entry.block() == 1 && entry.check == uint16_t(~check) &&
                   memcmp(entry.payload, &ALTITUDE_TAG, sizeof(ALTITUDE_TAG)) == 0) {
            memcpy(altitude_bits, entry.payload + sizeof(ALTITUDE_TAG), sizeof(*altitude_bits));
            break;
        }
        if (blocks == MAX_BLOCKS && altitude_bits == nullptr) {
            break;
        }
    }
    return blocks || (altitude_bits != nullptr && *altitude_bits != 0) ? Result::FOUND : Result::ABSENT;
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
    const uint32_t total = uint32_t(_entries) - count + blocks;
    if (total == 0) {
        return true;
    }
    return total <= 0xFFFF && records_end + TRAILER_SIZE + uint32_t(ENTRY_SIZE) * total <= area_size();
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

bool AP_Mission_Table::set(uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t records_end, uint32_t altitude_bits)
{
    const uint8_t slots = blocks + unsigned(altitude_bits != 0);
    if (slots == 0 || blocks > MAX_BLOCKS || item == 0 || item > MAX_ITEM ||
        !ready() || !fits(item, slots, records_end)) {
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
        return block == blocks ? make_altitude(item, record, data, blocks, altitude_bits) :
               make_entry(item, block, record, data);
    };
    if (exact && count == slots) {
        // the same slots: replace them where they are
        for (uint8_t block = 0; block < slots; block++) {
            if (!write_slot(first + block, entry_at(block))) {
                return false;
            }
        }
        return true;
    }
    while (count > 0) {
        if (!remove_slot(first)) {
            return false;
        }
        if (!locate(item, first, count, exact)) {
            return false;
        }
    }
    for (uint8_t block = 0; block < slots; block++) {
        if (!insert_slot(first + block, entry_at(block))) {
            return false;
        }
    }
    return true;
}

bool AP_Mission_Table::remove(uint16_t item)
{
    if (!ready()) {
        return false;
    }
    while (_entries != 0) {
        uint16_t first;
        uint16_t count;
        bool exact;
        if (!locate(item, first, count, exact)) {
            return false;
        }
        if (count == 0) {
            break;
        }
        if (!remove_slot(first)) {
            return false;
        }
    }
    return true;
}

bool AP_Mission_Table::truncate(uint16_t count)
{
    if (!ready()) {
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
