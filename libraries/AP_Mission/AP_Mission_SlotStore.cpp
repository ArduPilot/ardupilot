#include "AP_Mission_SlotStore.h"

#include <string.h>
#include <AP_Common/sorting.h>

// read the type and capacity of the slot at off. On failure h is set
// to look like an END marker
bool AP_Mission_SlotStore::read_header(uint16_t off, Header &h) const
{
    uint8_t b[2];
    if (!_storage.read_block(b, off, sizeof(b))) {
        // not an item or a FREE slot, for callers walking the sequence
        h = { TYPE_END, 0 };
        return false;
    }
    h.type = b[0];
    h.len = b[1];
    return true;
}

// return the offset of the DETACHED slot which the INDIRECT stub at off
// points to
uint16_t AP_Mission_SlotStore::read_pointer(uint16_t off) const
{
    uint8_t b[2] {};
    _storage.read_block(b, off+2, sizeof(b));
    return b[0] | (b[1] << 8);
}

// write the END marker after the last slot
void AP_Mission_SlotStore::write_end_marker()
{
    const uint8_t end = TYPE_END;
    _storage.write_block(_end, &end, 1);
}

// write zeroes to n bytes starting at off
static void write_zeroes(AP_Mission_SlotStore::Storage &storage, uint16_t off, uint16_t n)
{
    static const uint8_t zeroes[16] {};
    while (n > 0) {
        const uint16_t chunk = n < sizeof(zeroes) ? n : sizeof(zeroes);
        storage.write_block(off, zeroes, chunk);
        off += chunk;
        n -= chunk;
    }
}

// write an item into the primary slot at off, which has capacity cap,
// and zero the slack after the payload
void AP_Mission_SlotStore::write_slot(uint16_t off, uint8_t type, uint8_t cap, const uint8_t *payload, uint8_t len)
{
    const uint8_t h[2] { type, cap };
    _storage.write_block(off, h, sizeof(h));
    _storage.write_block(off+2, payload, len);
    write_zeroes(_storage, off+2+len, cap-len);
}

// write an item into a DETACHED slot at off. The item's code is the
// first payload byte, so the slot holds up to cap-1 bytes of payload
void AP_Mission_SlotStore::write_detached(uint16_t off, uint8_t cap, uint8_t type, const uint8_t *payload, uint8_t len)
{
    const uint8_t h[3] { TYPE_DETACHED, cap, type };
    _storage.write_block(off, h, sizeof(h));
    _storage.write_block(off+3, payload, len);
    write_zeroes(_storage, off+3+len, cap-1-len);
}

// turn the primary slot at off into an INDIRECT stub pointing to the
// DETACHED slot at target
void AP_Mission_SlotStore::write_indirect(uint16_t off, uint8_t cap, uint16_t target)
{
    const uint8_t b[4] { TYPE_INDIRECT, cap, uint8_t(target & 0xFF), uint8_t(target >> 8) };
    _storage.write_block(off, b, sizeof(b));
    write_zeroes(_storage, off+4, cap-2);
}

// mark the slot at off FREE, without merging it with its neighbours
void AP_Mission_SlotStore::mark_free(uint16_t off)
{
    const uint8_t type = TYPE_FREE;
    _storage.write_block(off, &type, 1);
    _have_free = true;
}

// free the slot at off and merge it with any FREE neighbours
void AP_Mission_SlotStore::free_slot(uint16_t off)
{
    mark_free(off);
    coalesce();
}

// empty the store by putting the END marker at its start
void AP_Mission_SlotStore::format()
{
    _end = _start;
    _count = 0;
    _have_free = false;
    write_end_marker();
}

// check that the stored slots are valid, then set up the item count,
// the RAM index and the end of the slots from them. If they are valid,
// DETACHED slots which nothing points to are freed and FREE slots are
// merged; if not, storage isn't changed
AP_Mission_SlotStore::ScanResult AP_Mission_SlotStore::scan(Metrics &metrics)
{
    _count = 0;
    _end = _start;
    _have_free = false;

    // pass 1: every slot must lie inside the area, and the sequence must
    // end with END
    uint16_t num_indirect = 0;
    uint16_t num_detached = 0;
    uint16_t off = _start;
    while (true) {
        if (off == _area_end) {
            // only room for an END marker
            uint8_t type;
            if (!_storage.read_block(&type, off, 1) || type != TYPE_END) {
                return ScanResult::CORRUPT;
            }
            break;
        }
        Header h;
        if (!read_header(off, h)) {
            return ScanResult::CORRUPT;
        }
        if (h.type == TYPE_END) {
            break;
        }
        if (uint32_t(off) + 2 + h.len > _area_end) {
            return ScanResult::CORRUPT;
        }
        if (is_primary(h.type)) {
            if (h.len < MIN_PRIMARY_CAPACITY) {
                return ScanResult::CORRUPT;
            }
            if (_count % INDEX_INTERVAL == 0) {
                if (!_index.expand_to_hold(_count / INDEX_INTERVAL + 1)) {
                    _count = 0;
                    return ScanResult::NO_MEMORY;
                }
                _index[_count / INDEX_INTERVAL] = off;
            }
            if (_count == UINT16_MAX) {
                return ScanResult::CORRUPT;
            }
            _count++;
            if (h.type == TYPE_INDIRECT) {
                num_indirect++;
            }
        } else if (h.type == TYPE_DETACHED) {
            if (h.len < 1) {
                return ScanResult::CORRUPT;
            }
            num_detached++;
        } else {
            _have_free = true;
        }
        off += 2 + h.len;
    }
    _end = off;

    // pass 2: every INDIRECT must point at its own DETACHED slot.
    // Collect the pointers, sort them, then check them off against
    // the DETACHED slots in address order.  Nothing is written until
    // the whole sequence has been validated.
    uint16_t *targets = nullptr;
    if (num_indirect > 0) {
        targets = NEW_NOTHROW uint16_t[num_indirect];
        if (targets == nullptr) {
            _count = 0;
            return ScanResult::NO_MEMORY;
        }
        uint16_t i = 0;
        Header h;
        for (off = _start; off < _end; off += 2 + h.len) {
            read_header(off, h);
            if (h.type == TYPE_INDIRECT) {
                targets[i++] = read_pointer(off);
            }
        }
        insertion_sort_uint16(targets, num_indirect);
        for (i = 1; i < num_indirect; i++) {
            if (targets[i] == targets[i-1]) {
                delete[] targets;
                return ScanResult::CORRUPT;
            }
        }
    }

    uint16_t matched = 0;
    Header h;
    for (off = _start; off < _end && num_indirect > 0; off += 2 + h.len) {
        read_header(off, h);
        if (h.type == TYPE_DETACHED && bisect_search_uint16(targets, num_indirect, off)) {
            matched++;
        }
    }
    if (matched != num_indirect) {
        // a pointer which isn't to the start of a DETACHED slot
        delete[] targets;
        return ScanResult::CORRUPT;
    }

    // pass 3: free orphan DETACHED slots, e.g. an old target whose
    // FREE marker didn't reach storage before power was lost
    const uint16_t orphans = num_detached - matched;
    for (off = _start; off < _end && orphans > 0; off += 2 + h.len) {
        read_header(off, h);
        if (h.type == TYPE_DETACHED &&
            (num_indirect == 0 || !bisect_search_uint16(targets, num_indirect, off))) {
            mark_free(off);
        }
    }
    delete[] targets;

    if (_have_free) {
        coalesce();
    }

    get_metrics(metrics);
    metrics.orphans = orphans;
    return ScanResult::OK;
}

// find the offset of item n's primary slot, stepping through the slots
// from the last item in the RAM index which isn't after it. Returns
// false if there is no item n
bool AP_Mission_SlotStore::primary_offset(uint16_t n, uint16_t &off) const
{
    if (n >= _count) {
        return false;
    }
    off = _index[n / INDEX_INTERVAL];
    uint16_t i = (n / INDEX_INTERVAL) * INDEX_INTERVAL;
    Header h;
    for (; off < _end; off += 2 + h.len) {
        if (!read_header(off, h)) {
            return false;
        }
        if (is_primary(h.type)) {
            if (i == n) {
                return true;
            }
            i++;
        }
    }
    return false;
}

// read item n, following its INDIRECT stub if it has been moved.
// capacity can be more than the item needs, as it includes slack
bool AP_Mission_SlotStore::read(uint16_t n, uint8_t &type, uint8_t *buf, uint8_t bufsize, uint8_t &capacity) const
{
    uint16_t off;
    if (!primary_offset(n, off)) {
        return false;
    }
    Header h;
    if (!read_header(off, h)) {
        return false;
    }
    uint16_t data_off;
    if (h.type == TYPE_INDIRECT) {
        const uint16_t target = read_pointer(off);
        Header th;
        if (!read_header(target, th) || th.type != TYPE_DETACHED || th.len < 1) {
            return false;
        }
        if (!_storage.read_block(&type, target+2, 1)) {
            return false;
        }
        capacity = th.len - 1;
        data_off = target + 3;
    } else {
        type = h.type;
        capacity = h.len;
        data_off = off + 2;
    }
    const uint8_t n_copy = capacity < bufsize ? capacity : bufsize;
    if (n_copy > 0 && !_storage.read_block(buf, data_off, n_copy)) {
        return false;
    }
    return true;
}

// add an item after the last slot. FREE slots are not reused, as the
// order of the primary slots is the order of the items
AP_Mission_SlotStore::Result AP_Mission_SlotStore::append(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (!is_item_code(type)) {
        return Result::BAD_ARGUMENT;
    }
    if (_count == UINT16_MAX) {
        return Result::NO_SPACE;
    }
    const uint8_t cap = len < MIN_PRIMARY_CAPACITY ? MIN_PRIMARY_CAPACITY : len;
    if (uint32_t(_end) + 2 + cap > _area_end) {
        return Result::NO_SPACE;
    }
    if (_count % INDEX_INTERVAL == 0) {
        if (!_index.expand_to_hold(_count / INDEX_INTERVAL + 1)) {
            return Result::NO_MEMORY;
        }
        _index[_count / INDEX_INTERVAL] = _end;
    }
    const uint16_t off = _end;
    _end += 2 + cap;
    write_slot(off, type, cap, payload, len);
    write_end_marker();
    _count++;
    return Result::OK;
}

// extend the slot at off from capacity cap to at least need, using the
// space after the last slot or a FREE slot directly after this one. The
// caller must then write the slot with its new capacity, newcap
bool AP_Mission_SlotStore::grow_in_place(uint16_t off, uint8_t cap, uint16_t need, uint8_t &newcap)
{
    if (need > MAX_CAPACITY) {
        return false;
    }
    const uint16_t next = off + 2 + cap;
    if (next == _end) {
        // last slot: extend into the space after END
        if (uint32_t(off) + 2 + need > _area_end) {
            return false;
        }
        _end = off + 2 + need;
        write_end_marker();
        newcap = need;
        return true;
    }
    Header h;
    if (!read_header(next, h) || h.type != TYPE_FREE) {
        return false;
    }
    const uint16_t combined = cap + 2 + h.len;
    if (need > combined) {
        return false;
    }
    const uint16_t remainder = combined - need;
    if (remainder >= 2) {
        // split what's left of the FREE slot off
        const uint8_t fh[2] { TYPE_FREE, uint8_t(remainder - 2) };
        _storage.write_block(off + 2 + need, fh, sizeof(fh));
        newcap = need;
    } else if (combined <= MAX_CAPACITY) {
        newcap = combined;
    } else {
        return false;
    }
    // the caller writes the slot's header with the new capacity
    return true;
}

// find room for a DETACHED slot with a capacity of at least need: the
// first FREE slot which is big enough, or else the space after the last
// slot. The caller must then write the slot
bool AP_Mission_SlotStore::allocate(uint8_t need, uint16_t &off, uint8_t &cap)
{
    if (_have_free) {
        // first fit
        Header h;
        for (uint16_t o = _start; o < _end; o += 2 + h.len) {
            read_header(o, h);
            if (h.type != TYPE_FREE || h.len < need) {
                continue;
            }
            const uint8_t remainder = h.len - need;
            if (remainder >= 2) {
                const uint8_t fh[2] { TYPE_FREE, uint8_t(remainder - 2) };
                _storage.write_block(o + 2 + need, fh, sizeof(fh));
                cap = need;
            } else {
                // a 1-byte remainder can't hold a slot; keep it as slack
                cap = h.len;
            }
            off = o;
            return true;
        }
    }
    if (uint32_t(_end) + 2 + need > _area_end) {
        return false;
    }
    off = _end;
    cap = need;
    _end += 2 + need;
    write_end_marker();
    return true;
}

// replace item n, in its own slot if it fits or that slot can grow,
// otherwise in a DETACHED slot. The item is unchanged if there isn't
// room
AP_Mission_SlotStore::Result AP_Mission_SlotStore::replace(uint16_t n, uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (!is_item_code(type) || len > MAX_CAPACITY - 1) {
        // a DETACHED slot needs one byte for the item code
        return Result::BAD_ARGUMENT;
    }
    uint16_t off;
    Header h;
    if (!primary_offset(n, off) || !read_header(off, h)) {
        return Result::BAD_INDEX;
    }
    const bool had_target = (h.type == TYPE_INDIRECT);
    const uint16_t old_target = had_target ? read_pointer(off) : 0;

    // 1 and 2: it fits the primary, perhaps after growing it; any
    // indirection goes away
    uint8_t cap = h.len;
    if (len <= cap || grow_in_place(off, h.len, len, cap)) {
        write_slot(off, type, cap, payload, len);
        if (had_target) {
            free_slot(old_target);
        }
        return Result::OK;
    }

    // 3: it fits the existing target
    if (had_target) {
        Header th;
        read_header(old_target, th);
        uint8_t tcap = th.len;
        if (1U + len <= tcap || grow_in_place(old_target, th.len, 1U + len, tcap)) {
            write_detached(old_target, tcap, type, payload, len);
            return Result::OK;
        }
    }

    // 4: move it to a new target.  The target is written before the
    // stub is repointed, so on failure the old item is untouched
    uint16_t toff;
    uint8_t tcap;
    if (!allocate(1 + len, toff, tcap)) {
        return Result::NO_SPACE;
    }
    write_detached(toff, tcap, type, payload, len);
    write_indirect(off, h.len, toff);
    if (had_target) {
        free_slot(old_target);
    }
    return Result::OK;
}

// remove items n onwards, and the DETACHED slots they point to
void AP_Mission_SlotStore::truncate(uint16_t n)
{
    if (n >= _count) {
        return;
    }
    if (n == 0) {
        format();
        return;
    }
    uint16_t off;
    if (!primary_offset(n, off)) {
        return;
    }
    Header h;
    for (; off < _end; off += 2 + h.len) {
        read_header(off, h);
        if (!is_primary(h.type)) {
            // FREE, or a DETACHED slot that may belong to an earlier
            // item; targets of removed items are freed via their stub
            continue;
        }
        if (h.type == TYPE_INDIRECT) {
            mark_free(read_pointer(off));
        }
        mark_free(off);
    }
    _count = n;
    coalesce();
}

// merge neighbouring FREE slots, and move the END marker back over any
// at the end
void AP_Mission_SlotStore::coalesce()
{
    const uint16_t NONE = UINT16_MAX;
    uint16_t run_start = NONE;     // FREE slot being merged into
    uint16_t run_len = 0;
    uint16_t trail_start = NONE;   // first of the FREE slots just before END
    uint16_t num_free = 0;
    uint16_t num_trail = 0;

    Header h;
    for (uint16_t off = _start; off < _end; off += 2 + h.len) {
        read_header(off, h);
        if (h.type != TYPE_FREE) {
            run_start = NONE;
            trail_start = NONE;
            num_trail = 0;
            continue;
        }
        if (trail_start == NONE) {
            trail_start = off;
        }
        num_trail++;
        if (run_start != NONE && run_len + 2 + h.len <= MAX_CAPACITY) {
            run_len += 2 + h.len;
            const uint8_t l = run_len;
            _storage.write_block(run_start + 1, &l, 1);
            num_trail--;
            continue;
        }
        run_start = off;
        run_len = h.len;
        num_free++;
    }

    if (trail_start != NONE) {
        _end = trail_start;
        write_end_marker();
        num_free -= num_trail;
    }
    _have_free = (num_free > 0);
}

// work out how much of the area is used, wasted and free
void AP_Mission_SlotStore::get_metrics(Metrics &m) const
{
    m = {};
    m.items = _count;

    Header h;
    for (uint16_t off = _start; off < _end; off += 2 + h.len) {
        read_header(off, h);
        if (is_item_code(h.type) || h.type == TYPE_DETACHED) {
            uint8_t code = h.type;
            uint8_t avail = h.len;
            if (h.type == TYPE_DETACHED) {
                _storage.read_block(&code, off+2, 1);
                avail = h.len - 1;
            }
            int16_t psize = _payload_size != nullptr ? _payload_size(code) : -1;
            if (psize < 0 || psize > avail) {
                psize = avail;
            } else if (h.type != TYPE_DETACHED && psize < MIN_PRIMARY_CAPACITY) {
                // every primary needs room for a pointer; that's not waste
                psize = MIN_PRIMARY_CAPACITY;
            }
            m.used += 2 + psize;
            m.waste += h.len - psize;
        } else {
            // INDIRECT stubs and FREE slots
            if (h.type == TYPE_INDIRECT) {
                m.indirect++;
            }
            m.waste += 2 + h.len;
        }
    }
    m.free = _area_end - _end;
    const uint32_t total = uint32_t(m.used) + m.waste;
    m.frag_pct = total > 0 ? (uint32_t(m.waste) * 100U) / total : 0;
}
