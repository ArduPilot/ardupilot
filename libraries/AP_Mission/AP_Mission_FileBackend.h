#pragma once

/*
  Mission storage held in a file and read through a small page cache, so
  the RAM used does not depend on the mission size.

  Only service(), run from the IO thread, calls the file. A caller that
  needs a page not in the cache asks for it and waits a bounded time for
  the IO thread to load it, so no other thread waits on the filesystem.
 */

#include "AP_Mission_Backend.h"
#include "AP_Mission_config.h"
#include <AP_HAL/AP_HAL.h>

#ifndef AP_MISSION_PAGE_SIZE
// bytes per cache page; larger pages mean fewer SD reads for a scan
#define AP_MISSION_PAGE_SIZE 4096
#endif // AP_MISSION_PAGE_SIZE

#ifndef AP_MISSION_CACHE_PAGES
#define AP_MISSION_CACHE_PAGES 4
#endif

// longest a caller waits for the IO thread to supply a page
#ifndef AP_MISSION_MISS_TIMEOUT_MS
#define AP_MISSION_MISS_TIMEOUT_MS 250
#endif

// positional file access the cache sits on
class AP_Mission_PageIO {
public:
    virtual bool read(uint32_t offset, void *dst, uint32_t n) = 0;
    virtual bool write(uint32_t offset, const void *src, uint32_t n) = 0;
    virtual bool sync() = 0;

    // true if a range can be addressed by the signed 32-bit file seek
    static bool seekable(uint64_t offset, uint64_t n) {
        return offset <= INT32_MAX && n <= INT32_MAX - offset;
    }
};

class AP_Mission_FileBackend final : public AP_Mission_Backend {
public:
    static constexpr uint32_t PAGE_SIZE = AP_MISSION_PAGE_SIZE;

    // service_inline: callers run service() themselves instead of waiting
    // for another thread. For single-threaded tests.
    AP_Mission_FileBackend(AP_Mission_PageIO &io, uint32_t size, uint8_t num_pages = AP_MISSION_CACHE_PAGES,
                           bool service_inline = false, uint32_t timeout_ms = AP_MISSION_MISS_TIMEOUT_MS);
    ~AP_Mission_FileBackend();

    // allocate the cache; false if there is no memory
    bool init();

    uint32_t size() const override { return _size; }
    // false if the page did not arrive in time or the file failed
    bool read(uint32_t offset, void *dst, size_t n) const override;
    bool write(uint32_t offset, const void *src, size_t n) override;
    // wait for every change to reach the file; false on timeout or failure
    bool flush() override;

    // the only code that calls the PageIO: load requested pages, write
    // dirty pages out, sync once none are left, read ahead.
    void service(uint32_t now_ms);

    // Forget every cached page, for when the file was changed behind the
    // cache. False, with nothing forgotten, if a page has changes not yet written.
    bool discard();

    // true while the last file access failed
    bool io_failed() const { return _io_failed; }

    struct Stats {
        uint32_t hits;
        uint32_t misses;
        uint32_t readaheads;
        uint32_t timeouts;
        uint32_t max_wait_us;   // longest a caller waited for a page
        uint32_t total_wait_us;
    };
    const Stats &stats() const { return _stats; }

private:
    struct Page {
        uint8_t *data;
        uint32_t number;    // NO_PAGE if empty or loading
        uint32_t last_use;
        uint32_t version;   // changes with every write
        bool dirty;
    };
    static constexpr uint32_t NO_PAGE = 0xFFFFFFFFU;
    static constexpr uint8_t WANT_MAX = 4;

    AP_Mission_PageIO &_io;
    const uint32_t _size;
    const uint8_t _num_pages;
    const bool _inline;
    const uint32_t _timeout_ms;
    Page *_pages;
    uint8_t *_bounce;      // copy of the page being written, so callers can keep editing

    // protects the page table and everything below, never held across file access
    mutable HAL_Semaphore _sem;
    // one service() at a time
    HAL_Semaphore _service_sem;

    // each caller waiting for the IO thread has a slot to be woken through
    static constexpr uint8_t WAITER_MAX = 4;
    struct Waiter {
        HAL_BinarySemaphore sem;
        bool used;
    };
    mutable Waiter _waiters[WAITER_MAX];

    mutable uint32_t _use_counter;
    mutable uint32_t _want[WANT_MAX];
    mutable uint8_t _num_wanted;
    mutable uint32_t _readahead;
    mutable Stats _stats;
    mutable bool _io_failed;
    mutable bool _needs_sync;
    mutable bool _flush_requested;
    // writes are numbered. A flush waits until the number it started
    // with has been synced, and gives up if a file access fails meanwhile
    mutable uint32_t _write_gen;
    uint32_t _durable_gen;
    uint32_t _fail_count;
    mutable uint32_t _last_write_ms;
    uint32_t _last_fail_ms;
    uint32_t _last_wanted;
    uint32_t _now_ms;       // time of the current service() call

    uint32_t page_length(uint32_t number) const;
    Page *find(uint32_t number) const;
    void add_want(uint32_t number) const;
    bool access(uint32_t number, uint32_t in_page, uint32_t chunk, const uint8_t *src, uint8_t *dst) const;
    int8_t acquire_waiter() const;
    void signal_waiters() const;
    bool wait_for_service(int8_t slot, uint32_t deadline_ms) const;
    bool any_dirty() const;

    // IO thread side
    bool load_wanted();
    bool load_page(uint32_t number, bool readahead);
    Page *choose_victim(bool allow_dirty, bool spare_newest);
    bool write_out(Page &p);
    bool write_out_lowest(uint32_t now_ms, bool force);
    void note_failure(bool failed);
};
