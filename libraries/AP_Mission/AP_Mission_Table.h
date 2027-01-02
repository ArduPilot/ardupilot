#pragma once

/*
  Extension table: precise values which do not fit a mission record.

  Mission records are untouched: item n lives at 4 + 15*n. Entries are
  kept at the very end of the mission area, sorted by item, so a mission
  with none has no overhead and is byte-for-byte what older firmware
  writes.

    ...| records -> free <- entries |  trailer  |   (end of area)

  Trailer, 8 bytes: magic:u32, entries:u16, version:u8, crc8 of the
  previous seven bytes.

  An entry, 12 bytes: item:u16 (bit 15 is set on a second block),
  payload[8], check:u16. The check is a CRC16 of the item's 15-byte
  record, the item field, the payload and the payload of the item's
  earlier entries, so an entry is only used while the record it was
  written for is unchanged and beside the entries it was written with.
  If older firmware edits an item, only that item loses its entry. An
  interrupted change which leaves new and old blocks together makes the
  later one invalid and the item falls back to its base value.

  Entry slot 0 is next to the trailer, and higher slots are at lower
  addresses, in increasing (item, block) order. Lookup is a binary
  search. The table is changed one slot at a time, with the entry count
  written last, so the entries a reader can see are always in order. If
  a write fails, other items keep their entries, except in prune(), which
  loses the entries it has not moved yet. If a write is torn, as in
  a power loss, a damaged slot can hide other entries from the search
  until the table is next rewritten, but no item ever reads a wrong value.
  An interrupted change can leave a duplicate, which lookup tolerates by
  using the first entry whose check passes.

  An entry whose check fails is stale. It keeps its place in the order, so
  that replacing an item does not move the rest of the table. A later item
  takes over a stale slot just before its own place, and prune() removes
  the others when their space is needed.
 */

#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED

#include "AP_Mission_Backend.h"

#include <AP_Common/AP_Common.h>

class AP_Mission_Table {
public:
    static constexpr uint8_t TRAILER_SIZE = 8;
    static constexpr uint8_t ENTRY_SIZE = 12;
    static constexpr uint8_t BLOCK_BYTES = 8;
    static constexpr uint8_t MAX_BLOCKS = 2;
    static constexpr uint8_t RECORD_BYTES = 15;
    static constexpr uint8_t RECORDS_START = 4;
    static constexpr uint16_t MAX_ITEM = 0x7FFF;

    enum class Result : uint8_t {
        ABSENT,
        FOUND,
        IO_ERROR,
    };

    explicit AP_Mission_Table(AP_Mission_Backend &backend) :
        _backend(&backend)
    {}

    CLASS_NO_COPY(AP_Mission_Table);

    // use another backend; the table is empty until load()
    void use(AP_Mission_Backend &backend) {
        _backend = &backend;
        _entries = 0;
        _stale = false;
        _unreadable = false;
        _ordered = true;
    }

    // read the trailer. records_end is the offset just past the last
    // mission record; a trailer which claims room records are using is
    // ignored. This reads 8 bytes however large the mission is. False if
    // the trailer could not be read: the table is then unknown, not empty,
    // and nothing changes it until a load succeeds
    bool load(uint32_t records_end);

    // true if the last load could not read the trailer
    bool unreadable() const { return _unreadable; }

    // retry the load if the last one failed. False if the table is still unknown
    bool ready();

    uint16_t entries() const { return _entries; }

    // bytes at the end of the area which mission records may not use
    uint32_t reserved_bytes() const {
        return _entries == 0 ? 0 : TRAILER_SIZE + uint32_t(ENTRY_SIZE) * _entries;
    }

    // find the entry for an item. record is the item's current record.
    // blocks is how many consecutive valid blocks were found; data has
    // room for MAX_BLOCKS * BLOCK_BYTES
    Result find(uint16_t item, const uint8_t *record, uint8_t *data, uint8_t &blocks) const;

    // true if setting blocks entries for item (0 discards it) leaves room
    // for the records, which end at records_end. False on a failed read
    bool fits(uint16_t item, uint8_t blocks, uint32_t records_end) const;

    // the last item with an entry. False if there is none or it cannot be read
    bool last_item(uint16_t &item) const;

    // set the entry for an item, replacing any it has. record must already
    // be stored, as the records tell which entries are stale. Nothing is
    // changed if it does not fit
    bool set(uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t records_end);

    // make any entry of an item stale. record is the item's current record
    bool discard(uint16_t item, const uint8_t *record);

    // true if there may be stale entries
    bool has_stale() const { return _stale; }

    // remove the stale entries, in one pass over the table
    bool prune();

    // remove the entries of every item from count upwards
    bool truncate(uint16_t count);

    // empty the table whatever the area held before, for a format this
    // firmware did not write
    bool erase();

    // the bytes of an entry and a trailer, for building a whole table
    static void pack_entry(uint8_t *out, uint16_t item, uint8_t block, const uint8_t *record, const uint8_t *data);
    static void pack_trailer(uint8_t *out, uint16_t entries);

private:
    AP_Mission_Backend *_backend;
    uint16_t _entries;
    uint32_t _records_end;
    bool _unreadable;
    bool _stale;
    bool _ordered;  // false if not known, as after a load

    struct PACKED Entry {
        uint16_t item_block;
        uint8_t payload[BLOCK_BYTES];
        uint16_t check;
        uint16_t item() const { return item_block & 0x7FFF; }
        uint8_t block() const { return item_block >> 15; }
        // sort key: the blocks of an item are adjacent and in order
        uint16_t key() const { return (item() << 1) | block(); }
    };
    static_assert(sizeof(Entry) == ENTRY_SIZE, "extension entry layout changed");

    uint32_t area_size() const { return _backend->size(); }
    uint32_t slot_offset(uint16_t slot) const {
        return area_size() - TRAILER_SIZE - (uint32_t(slot) + 1U) * ENTRY_SIZE;
    }
    bool read_slot(uint16_t slot, Entry &entry) const {
        return _backend->read(slot_offset(slot), &entry, sizeof(entry));
    }
    bool write_slot(uint16_t slot, const Entry &entry) {
        return _backend->write(slot_offset(slot), &entry, sizeof(entry));
    }
    bool write_count(uint16_t entries);

    static uint16_t entry_check(const uint8_t *record, uint16_t item_block, const uint8_t *payload, const uint8_t *prior, uint8_t prior_len);
    // data holds the item's blocks; the entry is block number block
    static Entry make_entry(uint16_t item, uint8_t block, const uint8_t *record, const uint8_t *data);

    // the record of an item. False if it is not readable
    bool read_record(uint16_t item, uint8_t *record) const;
    // true if the area can hold the record of an item
    bool has_record(uint16_t item) const;
    // true if the entry in a slot is known to be unused
    bool slot_is_stale(uint16_t slot) const;

    // true if the table is loaded and its entries are in order. Older
    // firmware can store records over the entries and leave the trailer.
    // What is left of the entries is then put in order first
    bool changeable();

    // how many slots just before this one are stale, up to a limit
    uint16_t stale_before(uint16_t slot, uint16_t limit) const;

    // first slot whose key is not below key
    bool lower_bound(uint16_t key, uint16_t &slot) const;
    // where an item's entries start, how many slots it has, and whether
    // they are exactly its blocks 0 .. n-1
    bool locate(uint16_t item, uint16_t &first, uint16_t &count, bool &exact) const;
    bool remove_slot(uint16_t slot);
    bool insert_slot(uint16_t slot, const Entry &entry);
};

#endif  // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
