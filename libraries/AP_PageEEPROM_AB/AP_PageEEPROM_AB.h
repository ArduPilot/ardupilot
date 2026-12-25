/*
 * Power-loss-safe A/B parameter storage for ST M95Pxx SPI page EEPROMs
 * (512-byte pages); the driver lists the supported parts.
 *
 * Region layout, in pages: bank A [0, BANK_PAGES), bank B [BANK_PAGES,
 * 2*BANK_PAGES), record slots 2*BANK_PAGES and 2*BANK_PAGES+1.
 *
 * A save writes changed pages to the inactive bank, verifies each page and
 * the whole bank, and commits with one ABMeta record in the next slot. Every
 * AB_ROTATE_COMMITS commits the store moves to the next region to spread
 * wear. Boot loads the newest record whose bank passes its CRC.
 *
 * After a power cut boot loads the last completed commit. Limits:
 * - edits not yet committed are lost
 * - edits still arriving after three rewrites of a save may commit in part
 * - if neither of the two newest banks loads, the store resets to zeros
 *   (reported; a cut first format may also report it)
 * - an unreadable record or bank fails init()
 * - assumes a cut page write damages only that page (ST AN5747 section 4)
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 */
#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_PageEEPROM_AB_config.h"

#if AP_PAGEEEPROM_AB_ENABLED
class AP_PageEEPROM_AB {
public:
    static const uint16_t PAGE_BYTES   = 512;
    static const uint8_t  BANK_PAGES  = HAL_STORAGE_SIZE / PAGE_BYTES;
    static const uint8_t  META_PAGE_0 = 2 * BANK_PAGES;
    static const uint16_t REGION_PAGES = META_PAGE_0 + 2;
    static const uint32_t REGION_SIZE  = (uint32_t)REGION_PAGES * PAGE_BYTES;
    static const uint32_t BANK_SIZE    = HAL_STORAGE_SIZE;

    static_assert(HAL_STORAGE_SIZE % PAGE_BYTES == 0,
                  "HAL_STORAGE_SIZE must be a multiple of 512");
    static_assert(BANK_PAGES <= 64,
                  "A/B dirty mask requires at most 64 pages (HAL_STORAGE_SIZE <= 32768)");

    // SPI read/write callbacks
    FUNCTOR_TYPEDEF(ReadFn,  bool, uint32_t, uint8_t *,       uint32_t);
    FUNCTOR_TYPEDEF(WriteFn, bool, uint32_t, const uint8_t *, uint32_t);

    AP_PageEEPROM_AB(uint8_t *buf, HAL_Semaphore &buf_sem,
                     ReadFn read_fn, WriteFn write_fn);

    // load the committed store into buf. chip_size sets how many regions are
    // rotated through (0: one). With no loadable bank the store is formatted
    // with zeros. False if a record or bank cannot be read, or the format fails
    bool init(uint32_t chip_size = 0);

    // advance the state machine one step; blocks for a page write and its
    // read-back, or a whole-bank read when committing
    void timer_tick(void);

    // called (under buf_sem) when a byte range in buf has been modified.
    void mark_dirty(uint16_t loc, uint16_t length);

    // false on a fault, or if writes have been pending for 60 s
    bool healthy(void) const;

    // state accessors
    bool idle(void)  const { return _state == AB_IDLE;  }
    bool fault(void) const { return _state == AB_FAULT; }

    // commit pending edits now, skipping the settle wait
    void request_flush(void) { _flush = true; }
    // true when the last edit has been committed
    bool synced(void) const { return _state == AB_IDLE && !_rotating && _mask[_active_bank] == 0; }

    // settle period override, for tests
    void set_settle_ms(uint32_t ms) { _settle_ms = ms; }

    // commits per region, for tests; 0 disables rotation
    void set_rotate_commits(uint32_t commits) { _rotate_commits = commits; }

    // region currently holding the committed store
    uint16_t region(void) const { return _region; }

    // what init() had to recover from
    enum Recovery : uint8_t {
        RECOVERY_NONE,          // newest record loaded, or a blank chip formatted
        RECOVERY_OLDER_COPY,    // newest bank failed its CRC (damaged after its commit)
        RECOVERY_REFORMATTED,   // no loadable bank on a non-blank chip: store reset
    };
    Recovery recovery(void) const { return _recovery; }

private:
    // on-chip metadata record, in the two slots of each region
    struct PACKED ABMeta {
        uint8_t  magic[4];      // {'A','B','P','E'} - pre-filter before CRC
        uint8_t  version;       // AB_VERSION
        uint8_t  active_bank;   // 0 = Bank A, 1 = Bank B
        uint16_t region;        // region this record belongs to
        uint32_t seq;           // monotonic commit counter - highest valid wins
        uint32_t bank_crc;      // crc32 over HAL_STORAGE_SIZE bytes of active bank
        uint32_t record_crc;    // crc32 over all preceding fields
    };

    enum ABState : uint8_t {
        AB_IDLE,        // quiescent; waiting for dirty writes then settle period
        AB_WRITING,     // writing and verifying one dirty page per tick
        AB_COMMITTING,  // whole-bank readback, then the record write
        AB_FAULT,       // three failed attempts: saving stops until reboot
    };

    uint8_t       *_buf;
    HAL_Semaphore &_sem;
    ReadFn         _read_fn;
    WriteFn        _write_fn;

    ABState  _state;
    Recovery _recovery;
    uint8_t  _active_bank;      // 0 = A, 1 = B
    uint16_t _region;           // region holding the active bank
    uint16_t _regions;          // number of regions that fit in the chip
    uint16_t _target_region;    // region being written while _rotating
    bool     _rotating;         // current cycle copies the store to _target_region
    bool     _flush;            // skip the settle wait until nothing is pending
    uint32_t _rotate_commits;   // commits spent in a region before moving on
    uint32_t _seq_max;          // seq of the committed record
    uint64_t _mask[2];          // per-bank page-dirty bits; bit n = 512-byte page n
    uint64_t _latched;          // pages this save writes
    uint16_t _page_cursor;      // next bit to service within _latched
    uint32_t _settle_timer;     // millis() of last mark_dirty call
    uint32_t _first_dirty_ms;   // millis() the current postpone window started
    uint32_t _last_empty_ms;    // millis() of the last commit, or of a tick with nothing pending
    uint32_t _settle_ms;        // configurable settle period (default AB_SETTLE_MS)
    uint8_t  _page_buf[PAGE_BYTES]; // page staging for timer_tick(), kept off the thread stack
    uint8_t  _verify_failures;  // consecutive failed commit attempts
    uint8_t  _page_failures;    // consecutive failed writes of the current page
    uint8_t  _redo_rounds;      // rewrites of pages edited during this save

    // all dirty bits of one bank
    static constexpr uint64_t ALL_PAGES = ~(uint64_t)0 >> (64 - BANK_PAGES);

    static uint32_t _region_base(uint16_t region) { return (uint32_t)region * REGION_SIZE; }
    uint16_t _region_for_seq(uint32_t seq) const;
    bool _bank_matches(uint32_t base);
    void _commit_failed(const char *step);
    bool _meta_valid(const ABMeta &meta, uint16_t region) const;
    bool _write_meta(uint16_t region, uint8_t slot, const ABMeta &meta);
    bool _read_meta(uint16_t region, uint8_t slot, ABMeta &meta);
};
#endif // AP_PAGEEEPROM_AB_ENABLED
