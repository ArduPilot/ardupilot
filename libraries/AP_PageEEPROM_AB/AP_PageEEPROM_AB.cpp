/*
 * AP_PageEEPROM_AB.cpp - power-loss-safe A/B storage for ST M95Pxx SPI Page EEPROMs.
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 */
#include "AP_PageEEPROM_AB.h"

#if AP_PAGEEEPROM_AB_ENABLED

#include <AP_Math/crc.h>
#include <stdio.h>

// on-chip record format
#define AB_VERSION 1U

// default settle period: begin flushing only after this many ms of no new dirty writes
#define AB_SETTLE_MS 500U

// a steady stream of edits is still saved after this many settle periods
#define AB_MAX_POSTPONE_SETTLES 4U

// commits spent in one region before the store moves to the next one
#define AB_ROTATE_COMMITS 1024U

// consecutive failed attempts before giving up
#define AB_VERIFY_RETRIES 3U

// healthy() is false once writes have been pending this long
#define AB_HEALTHY_TIMEOUT_MS 60000U

extern const AP_HAL::HAL &hal;

AP_PageEEPROM_AB::AP_PageEEPROM_AB(uint8_t *buf, HAL_Semaphore &buf_sem,
                                    ReadFn read_fn, WriteFn write_fn)
    : _buf(buf),
      _sem(buf_sem),
      _read_fn(read_fn),
      _write_fn(write_fn),
      _rotate_commits(AB_ROTATE_COMMITS),
      _settle_ms(AB_SETTLE_MS)
{
}

bool AP_PageEEPROM_AB::_read_meta(uint16_t region, uint8_t slot, ABMeta &meta)
{
    uint32_t offset = _region_base(region) + (uint32_t)(META_PAGE_0 + slot) * PAGE_BYTES;
    return _read_fn(offset, (uint8_t *)&meta, sizeof(meta));
}

bool AP_PageEEPROM_AB::_write_meta(uint16_t region, uint8_t slot, const ABMeta &meta)
{
    uint32_t offset = _region_base(region) + (uint32_t)(META_PAGE_0 + slot) * PAGE_BYTES;
    // read back: an ignored write leaves an older valid record in the slot
    ABMeta check;
    return _write_fn(offset, (const uint8_t *)&meta, sizeof(meta)) &&
           _read_fn(offset, (uint8_t *)&check, sizeof(check)) &&
           memcmp(&check, &meta, sizeof(meta)) == 0;
}

// a record is only accepted in the region it claims, so stale copies of a
// record cannot be picked up from somewhere else
bool AP_PageEEPROM_AB::_meta_valid(const ABMeta &meta, uint16_t region) const
{
    if (memcmp(meta.magic, "ABPE", 4) != 0 || meta.active_bank > 1) {
        return false;
    }
    if (meta.version != AB_VERSION || meta.region != region) {
        return false;
    }
    return crc_crc32(0, (const uint8_t *)&meta, offsetof(ABMeta, record_crc)) == meta.record_crc;
}

// a commit step failed: stay in COMMITTING to retry, fault after the last attempt
void AP_PageEEPROM_AB::_commit_failed(const char *step)
{
    _verify_failures++;
    ::printf("PageEEPROM_AB: %s failed, attempt %u\n", step, (unsigned)_verify_failures);
    if (_verify_failures >= AB_VERIFY_RETRIES) {
        _state = AB_FAULT;
    }
}

// true if the bank at base holds what _buf holds
bool AP_PageEEPROM_AB::_bank_matches(uint32_t base)
{
    for (uint16_t p = 0; p < BANK_PAGES; p++) {
        if (!_read_fn(base + (uint32_t)p * PAGE_BYTES, _page_buf, PAGE_BYTES) ||
            memcmp(_page_buf, &_buf[p * PAGE_BYTES], PAGE_BYTES) != 0) {
            return false;
        }
    }
    return true;
}

// region that should hold the commit with this sequence number
uint16_t AP_PageEEPROM_AB::_region_for_seq(uint32_t seq) const
{
    if (_regions < 2 || _rotate_commits == 0) {
        return _region;
    }
    return (seq / _rotate_commits) % _regions;
}

/*
  load the newest record whose bank passes its CRC, else the next one. If none
  loads, format bank A with zeros above every seq seen. Returns false if a
  record or bank cannot be read, or if the format cannot be written
*/
bool AP_PageEEPROM_AB::init(uint32_t chip_size)
{
    _regions = chip_size / REGION_SIZE;
    if (_regions == 0) {
        _regions = 1;
    }
    _region = 0;
    _rotating = false;
    _verify_failures = 0;
    _page_failures = 0;
    _recovery = RECOVERY_NONE;
    bool bank_failed = false;
    bool invalid_record = false;
    uint32_t seq_seen = 0;

    // keep the two valid records with the highest seq
    ABMeta   best[2] = {};
    uint16_t best_region[2] = {};
    uint8_t  found = 0;

    for (uint16_t r = 0; r < _regions; r++) {
        for (uint8_t s = 0; s < 2; s++) {
            ABMeta meta;
            if (!_read_meta(r, s, meta)) {
                // it may be the newest record: load nothing
                ::printf("PageEEPROM_AB: read error, not loading\n");
                return false;
            }
            if (!_meta_valid(meta, r)) {
                // anything but an erased slot means records existed
                const uint8_t *b = (const uint8_t *)&meta;
                for (uint8_t k = 0; k < sizeof(meta); k++) {
                    if (b[k] != 0xFF) {
                        invalid_record = true;
                        break;
                    }
                }
                continue;
            }
            if (meta.seq > seq_seen) {
                seq_seen = meta.seq;
            }
            if (found == 0 || meta.seq > best[0].seq) {
                best[1]        = best[0];
                best_region[1] = best_region[0];
                best[0]        = meta;
                best_region[0] = r;
            } else if (found < 2 || meta.seq > best[1].seq) {
                best[1]        = meta;
                best_region[1] = r;
            }
            if (found < 2) {
                found++;
            }
        }
    }

    for (uint8_t i = 0; i < found; i++) {
        uint32_t bank_base = _region_base(best_region[i]) + (uint32_t)best[i].active_bank * BANK_SIZE;
        EXPECT_DELAY_MS(120);
        if (!_read_fn(bank_base, _buf, BANK_SIZE)) {
            // an older bank would be copied over this one: load nothing
            ::printf("PageEEPROM_AB: read error, not loading\n");
            return false;
        }
        if (crc_crc32(0, _buf, BANK_SIZE) != best[i].bank_crc) {
            ::printf("PageEEPROM_AB: region%u bank%u CRC mismatch, trying other\n",
                     (unsigned)best_region[i], (unsigned)best[i].active_bank);
            bank_failed = true;
            continue;
        }
        if (bank_failed) {
            _recovery = RECOVERY_OLDER_COPY;
        }
        _seq_max     = best[i].seq;
        _active_bank = best[i].active_bank;
        _region      = best_region[i];
        _mask[_active_bank]     = 0;
        _mask[_active_bank ^ 1] = ALL_PAGES;
        _settle_timer    = AP_HAL::millis();
        _first_dirty_ms  = _settle_timer;
        _last_empty_ms   = AP_HAL::millis();
        _state           = AB_IDLE;
        ::printf("PageEEPROM_AB: open region=%u bank=%u seq=%u\n",
                 (unsigned)_region, (unsigned)_active_bank, (unsigned)_seq_max);
        return true;
    }

    // records without a usable bank mean the stored parameters are lost
    if (found != 0 || invalid_record) {
        _recovery = RECOVERY_REFORMATTED;
    }
    memset(_buf, 0, BANK_SIZE);

    // start above every seq on the chip so no old record can win later
    const uint32_t seq = seq_seen + 1;
    _region = _region_for_seq(seq);

    ABMeta meta0 = {};
    memcpy(meta0.magic, "ABPE", 4);
    meta0.version     = AB_VERSION;
    meta0.active_bank = 0;
    meta0.region      = _region;
    meta0.seq         = seq;
    meta0.bank_crc    = crc_crc32(0, _buf, BANK_SIZE);
    meta0.record_crc  = crc_crc32(0, (const uint8_t *)&meta0, offsetof(ABMeta, record_crc));

    // the bank must read back as written before its record is written
    bool written = false;
    EXPECT_DELAY_MS(1200);
    for (uint8_t i = 0; i < AB_VERIFY_RETRIES && !written; i++) {
        written = _write_fn(_region_base(_region), _buf, BANK_SIZE) &&
                  _bank_matches(_region_base(_region));
    }
    if (!written || !_write_meta(_region, (uint8_t)(seq % 2), meta0)) {
        ::printf("PageEEPROM_AB: format write failed\n");
        return false;
    }

    _seq_max     = seq;
    _active_bank = 0;
    _mask[0]     = 0;
    _mask[1]     = ALL_PAGES;
    _settle_timer  = AP_HAL::millis();
    _first_dirty_ms = _settle_timer;
    _last_empty_ms = AP_HAL::millis();
    _state         = AB_IDLE;
    ::printf("PageEEPROM_AB: formatted region=%u bank=0 seq=%u\n",
             (unsigned)_region, (unsigned)_seq_max);
    return true;
}

/*
  advance the A/B state machine one step. Writes go to the inactive bank, or
  for a rotating commit, every page to bank A of the next region
*/
void AP_PageEEPROM_AB::timer_tick(void)
{
    if (_state == AB_FAULT) {
        return;
    }

    uint8_t inactive = _active_bank ^ 1;

    // where the current cycle writes
    uint16_t target_region = _rotating ? _target_region : _region;
    uint8_t  target_bank   = _rotating ? 0 : inactive;

    if (_state == AB_IDLE) {
        if ((_mask[0] | _mask[1]) == 0) {
            _last_empty_ms = AP_HAL::millis();
            _flush = false;
            return;
        }
        const uint32_t now = AP_HAL::millis();
        if (!_flush && now - _settle_timer < _settle_ms &&
            now - _first_dirty_ms < _settle_ms * AB_MAX_POSTPONE_SETTLES) {
            return;
        }
        _target_region = _region_for_seq(_seq_max + 1);
        _rotating = (_target_region != _region);
        {
            // take the pending pages; later edits go into a fresh mask
            WITH_SEMAPHORE(_sem);
            _first_dirty_ms = now;
            if (_rotating) {
                // new region is out of date: copy the whole store; _mask[0] now
                // tracks its bank A
                _latched = ALL_PAGES;
                _mask[0] = 0;
            } else {
                _latched = _mask[inactive];
                _mask[inactive] = 0;
            }
        }
        if (_latched == 0) {
            _last_empty_ms = AP_HAL::millis();
            return;
        }
        _page_cursor = 0;
        _redo_rounds = 0;
        _state = AB_WRITING;
        return;
    }

    if (_state == AB_WRITING) {
        // find next set bit in _latched from _page_cursor onwards
        uint64_t remaining = (_page_cursor < 64U) ? (_latched >> _page_cursor) : 0;
        if (remaining == 0) {
            _state = AB_COMMITTING;
            return;
        }
        uint16_t bit = (uint16_t)__builtin_ctzll(remaining);
        uint16_t p   = _page_cursor + bit;
        _page_cursor  = p + 1;

        uint32_t flash_offset = _region_base(target_region) + (uint32_t)target_bank * BANK_SIZE
                                + (uint32_t)p * PAGE_BYTES;
        {
            WITH_SEMAPHORE(_sem);
            memcpy(_page_buf, &_buf[p * PAGE_BYTES], PAGE_BYTES);
        }

        const uint32_t page_crc = crc_crc32(0, _page_buf, PAGE_BYTES);
        EXPECT_DELAY_MS(400); // write and read back, each with driver retries
        // a page that failed or did not program is written again on the next tick
        if (!_write_fn(flash_offset, _page_buf, PAGE_BYTES) ||
            !_read_fn(flash_offset, _page_buf, PAGE_BYTES) ||
            crc_crc32(0, _page_buf, PAGE_BYTES) != page_crc) {
            _page_cursor = p;
            _page_failures++;
            ::printf("PageEEPROM_AB: page %u write failed, attempt %u\n",
                     (unsigned)p, (unsigned)_page_failures);
            if (_page_failures >= AB_VERIFY_RETRIES) {
                _state = AB_FAULT;
            }
            return;
        }
        _page_failures = 0;
        return;
    }

    if (_state == AB_COMMITTING) {
        // read the target bank back through _page_buf: CRC it and compare with _buf
        uint32_t bank_base = _region_base(target_region) + (uint32_t)target_bank * BANK_SIZE;
        uint32_t bank_crc = 0;
        uint64_t differs = 0;

        EXPECT_DELAY_MS(120);
        for (uint16_t p = 0; p < BANK_PAGES; p++) {
            if (!_read_fn(bank_base + (uint32_t)p * PAGE_BYTES, _page_buf, PAGE_BYTES)) {
                // check again on the next tick
                _commit_failed("readback");
                return;
            }
            bank_crc = crc_crc32(bank_crc, _page_buf, PAGE_BYTES);
            WITH_SEMAPHORE(_sem);
            if (memcmp(_page_buf, &_buf[p * PAGE_BYTES], PAGE_BYTES) != 0) {
                differs |= (uint64_t)1 << p;
            }
        }

        // a differing page that is not dirty again did not program:
        // rewrite it instead of committing
        uint64_t bad;
        {
            WITH_SEMAPHORE(_sem);
            bad = differs & ~_mask[target_bank];
            _mask[target_bank] |= bad;
        }
        if (bad != 0) {
            _verify_failures++;
            ::printf("PageEEPROM_AB: readback differs region %u bank %u, attempt %u\n",
                     (unsigned)target_region, (unsigned)target_bank, (unsigned)_verify_failures);
            _state = (_verify_failures >= AB_VERIFY_RETRIES) ? AB_FAULT : AB_IDLE;
            return;
        }

        // pages edited during the save: write them again so the commit is not
        // a mix of old and new pages
        if (differs != 0 && _redo_rounds < AB_VERIFY_RETRIES) {
            _redo_rounds++;
            WITH_SEMAPHORE(_sem);
            _mask[target_bank] &= ~differs;
            _latched = differs;
            _page_cursor = 0;
            _state = AB_WRITING;
            return;
        }

        ABMeta meta = {};
        memcpy(meta.magic, "ABPE", 4);
        meta.version     = AB_VERSION;
        meta.active_bank = target_bank;
        meta.region      = target_region;
        meta.seq         = _seq_max + 1;
        meta.bank_crc    = bank_crc;
        meta.record_crc  = crc_crc32(0, (const uint8_t *)&meta, offsetof(ABMeta, record_crc));

        // write to the next ping-pong slot - this single PGWR is the atomic commit point
        uint8_t slot = (uint8_t)((_seq_max + 1) % 2);
        EXPECT_DELAY_MS(250);
        if (!_write_meta(target_region, slot, meta)) {
            // this slot never holds the newest record: safe to write again
            _commit_failed("record write");
            return;
        }

        _verify_failures = 0;
        _seq_max++;
        _active_bank   = target_bank;
        _region        = target_region;
        _last_empty_ms = AP_HAL::millis();
        _state         = AB_IDLE;
        if (_rotating) {
            // bank B of the new region is out of date
            WITH_SEMAPHORE(_sem);
            _mask[1] = ALL_PAGES;
            _rotating = false;
        }
    }
}

/*
  mark a byte range in _buf as dirty relative to both banks.
  Must be called under buf_sem (already held by Storage::write_block).
*/
void AP_PageEEPROM_AB::mark_dirty(uint16_t loc, uint16_t length)
{
    if (length == 0) {
        return;
    }
    uint16_t start_page = loc / PAGE_BYTES;
    uint16_t end_page   = (uint16_t)((loc + length - 1) / PAGE_BYTES);
    uint64_t page_mask  = 0;
    for (uint16_t p = start_page; p <= end_page; p++) {
        page_mask |= (uint64_t)1 << p;
    }
    if ((_mask[0] | _mask[1]) == 0) {
        _first_dirty_ms = AP_HAL::millis();
    }
    _mask[0] |= page_mask;
    _mask[1] |= page_mask;
    _settle_timer = AP_HAL::millis();
}

bool AP_PageEEPROM_AB::healthy(void) const
{
    if (_state == AB_FAULT) {
        return false;
    }
    return AP_HAL::millis() - _last_empty_ms < AB_HEALTHY_TIMEOUT_MS;
}

#endif // AP_PAGEEEPROM_AB_ENABLED
