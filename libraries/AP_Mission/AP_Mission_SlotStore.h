#pragma once

/*
  A store of variable-length typed slots, used for mission items.

  The area is a sequence of slots, one straight after another, ended
  by an END byte:

    slot: type:u8 len:u8 payload[len]

  len is the slot's capacity.  Payload bytes beyond what the slot's
  contents need are slack, written as zero and never read.

  Item n (counting from 0) is the n'th "primary" slot in address order;
  a primary is a slot holding an item code or an INDIRECT stub.  An item
  which no longer fits its primary slot is moved to a DETACHED slot
  elsewhere and the primary becomes an INDIRECT stub pointing at it.
  The stub is removed again when a later write fits the primary.  A
  stub never points at another stub, and primaries never move once
  written, so the RAM index only changes on append and truncate.
 */

#include <stdint.h>
#include <stddef.h>
#include <AP_Common/AP_Common.h>
#include <AP_Common/AP_ExpandingArray.h>

class AP_Mission_SlotStore {
public:

    // byte access to the area the store lives in
    class Storage {
    public:
        // read n bytes from offset src into dst; false on failure
        virtual bool read_block(void *dst, uint16_t src, size_t n) const = 0;
        // write n bytes from src to offset dst; false on failure
        virtual bool write_block(uint16_t dst, const void *src, size_t n) = 0;
    };

    // returns the payload size an item code needs, or -1 if the code is
    // unknown; used for the slack figures in Metrics and nothing else
    typedef int16_t (*PayloadSizeFn)(uint8_t code);

    // slot types; 0x01 to 0xFC are item codes
    static constexpr uint8_t TYPE_FREE = 0x00;
    static constexpr uint8_t TYPE_DETACHED = 0xFD;
    static constexpr uint8_t TYPE_INDIRECT = 0xFE;
    static constexpr uint8_t TYPE_END = 0xFF;

    static constexpr uint8_t MIN_PRIMARY_CAPACITY = 2;  // room for an INDIRECT pointer
    static constexpr uint8_t MAX_CAPACITY = 255;

    // the RAM index holds the offset of every 16th item's slot. Slots
    // vary in length, so finding an item means stepping through the
    // slots before it; starting from the index keeps that short, for
    // 2 bytes of RAM per 16 items
    static constexpr uint16_t INDEX_INTERVAL = 16;

    // true if type is an item code rather than a special slot type
    static bool is_item_code(uint8_t type) {
        return type != TYPE_FREE && type < TYPE_DETACHED;
    }

    // payload_size may be nullptr, in which case Metrics counts slack as
    // used
    AP_Mission_SlotStore(Storage &storage, PayloadSizeFn payload_size) :
        _storage(storage),
        _payload_size(payload_size)
    {}

    CLASS_NO_COPY(AP_Mission_SlotStore);

    // set the bytes [start, end) the store occupies, which must be at
    // least one; call scan() or format() afterwards.  The last byte is
    // kept for the END marker, so there always is one.  Without it, a
    // change in the size of the area could go unnoticed
    void set_area(uint16_t start, uint16_t end) {
        _start = start;
        _area_end = end - 1;
        _end = start;
        _count = 0;
    }

    struct Metrics {
        uint16_t items;       // number of items
        uint16_t indirect;    // number of INDIRECT stubs
        uint16_t used;        // header and payload bytes of live items
        uint16_t waste;       // stubs, slack, FREE slots and DETACHED overhead
        uint16_t free;        // bytes which more slots could use
        uint8_t frag_pct;     // waste / (used + waste)
        uint16_t orphans;     // DETACHED slots nothing pointed at, freed by the scan
    };

    enum class ScanResult : uint8_t {
        OK,
        CORRUPT,              // the sequence is unusable; format() it
        NO_MEMORY,            // no RAM for the index; the store is left alone
    };

    // walk the area, validate the sequence, free orphan DETACHED slots and
    // build the RAM index.  metrics is filled in on success
    ScanResult scan(Metrics &metrics);

    // empty the store
    void format();

    enum class Result : uint8_t {
        OK,
        NO_SPACE,
        BAD_INDEX,
        BAD_ARGUMENT,
        NO_MEMORY,
    };

    // number of items in the store
    uint16_t count() const { return _count; }

    // bytes which more slots could use
    uint16_t tail_free() const { return _area_end - _end; }

    // the most items the area can hold, all of the smallest size
    uint16_t max_items() const { return (_area_end - _start) / (2 + MIN_PRIMARY_CAPACITY); }

    // read item n.  type is the item code; up to bufsize bytes of
    // payload are copied into buf, and capacity is set to the number
    // of payload bytes the slot holds
    bool read(uint16_t n, uint8_t &type, uint8_t *buf, uint8_t bufsize, uint8_t &capacity) const;

    // add an item after the last one
    Result append(uint8_t type, const uint8_t *payload, uint8_t len);

    // replace item n
    Result replace(uint16_t n, uint8_t type, const uint8_t *payload, uint8_t len);

    // remove items n onwards
    void truncate(uint16_t n);

    // walk the area and work out the fragmentation figures
    void get_metrics(Metrics &metrics) const;

private:
    Storage &_storage;
    const PayloadSizeFn _payload_size;

    uint16_t _start;      // offset of the first slot
    uint16_t _area_end;   // where slots must end: offset of the area's last byte
    uint16_t _end;        // offset of the END marker
    uint16_t _count;      // number of primaries
    bool _have_free;      // there may be FREE slots before _end

    // the RAM index: offset of the primary slot of items 0, 16, 32...
    AP_ExpandingArray<uint16_t> _index{32};

    struct Header {
        uint8_t type;
        uint8_t len;
    };

    bool read_header(uint16_t off, Header &h) const;
    uint16_t read_pointer(uint16_t off) const;
    void write_end_marker();

    // write a slot of capacity cap holding payload; slack is zeroed
    void write_slot(uint16_t off, uint8_t type, uint8_t cap, const uint8_t *payload, uint8_t len);
    void write_detached(uint16_t off, uint8_t cap, uint8_t type, const uint8_t *payload, uint8_t len);
    void write_indirect(uint16_t off, uint8_t cap, uint16_t target);
    void mark_free(uint16_t off);
    void free_slot(uint16_t off);

    // extend the slot at off from capacity cap to at least need, using
    // the space after END or a FREE slot following it
    bool grow_in_place(uint16_t off, uint8_t cap, uint16_t need, uint8_t &newcap);

    // find space for a slot with capacity need; returns false if none
    bool allocate(uint8_t need, uint16_t &off, uint8_t &cap);

    // merge neighbouring FREE slots and give a FREE tail back to END
    void coalesce();

    // offset of the primary slot of item n
    bool primary_offset(uint16_t n, uint16_t &off) const;

    // true if a slot of this type stands for an item
    static bool is_primary(uint8_t type) {
        return is_item_code(type) || type == TYPE_INDIRECT;
    }
};
