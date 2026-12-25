#include "AP_Mission_FileBackend.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

extern const AP_HAL::HAL &hal;

AP_Mission_FileBackend::AP_Mission_FileBackend(AP_Mission_PageIO &io, uint32_t size, uint8_t num_pages,
                                               bool service_inline, uint32_t timeout_ms) :
    _io(io),
    _size(size),
    _num_pages(num_pages),
    _inline(service_inline),
    _timeout_ms(timeout_ms),
    _pages(nullptr),
    _bounce(nullptr),
    _use_counter(0),
    _num_wanted(0),
    _readahead(NO_PAGE),
    _stats{},
    _io_failed(false),
    _needs_sync(false),
    _flush_requested(false),
    _write_gen(0),
    _durable_gen(0),
    _fail_count(0),
    _last_write_ms(0),
    _last_fail_ms(0),
    _last_wanted(NO_PAGE),
    _now_ms(0)
{
}

AP_Mission_FileBackend::~AP_Mission_FileBackend()
{
    if (_pages != nullptr) {
        for (uint8_t i = 0; i < _num_pages; i++) {
            delete[] _pages[i].data;
        }
        delete[] _pages;
    }
    delete[] _bounce;
}

bool AP_Mission_FileBackend::init()
{
    _pages = NEW_NOTHROW Page[_num_pages];
    _bounce = NEW_NOTHROW uint8_t[PAGE_SIZE];
    if (_pages == nullptr || _bounce == nullptr) {
        return false;
    }
    for (uint8_t i = 0; i < _num_pages; i++) {
        _pages[i].data = NEW_NOTHROW uint8_t[PAGE_SIZE];
        if (_pages[i].data == nullptr) {
            return false;
        }
        _pages[i].number = NO_PAGE;
    }
    return true;
}

uint32_t AP_Mission_FileBackend::page_length(uint32_t number) const
{
    return MIN(PAGE_SIZE, _size - number * PAGE_SIZE);
}

// callers hold _sem for everything that follows until the IO thread side

AP_Mission_FileBackend::Page *AP_Mission_FileBackend::find(uint32_t number) const
{
    for (uint8_t i = 0; i < _num_pages; i++) {
        if (_pages[i].number == number) {
            return &_pages[i];
        }
    }
    return nullptr;
}

void AP_Mission_FileBackend::add_want(uint32_t number) const
{
    for (uint8_t i = 0; i < _num_wanted; i++) {
        if (_want[i] == number) {
            return;
        }
    }
    if (_num_wanted < WANT_MAX) {
        _want[_num_wanted++] = number;
    }
}

bool AP_Mission_FileBackend::discard()
{
    // not while service() has a page in flight
    WITH_SEMAPHORE(_service_sem);
    WITH_SEMAPHORE(_sem);
    if (_pages == nullptr || any_dirty()) {
        return false;
    }
    for (uint8_t i = 0; i < _num_pages; i++) {
        _pages[i].number = NO_PAGE;
    }
    _num_wanted = 0;
    _readahead = NO_PAGE;
    return true;
}

bool AP_Mission_FileBackend::any_dirty() const
{
    for (uint8_t i = 0; i < _num_pages; i++) {
        if (_pages[i].number != NO_PAGE && _pages[i].dirty) {
            return true;
        }
    }
    return false;
}

// find a free wake-up slot; call with _sem held
int8_t AP_Mission_FileBackend::acquire_waiter() const
{
    for (uint8_t i = 0; i < WAITER_MAX; i++) {
        if (!_waiters[i].used) {
            _waiters[i].used = true;
            // drop a wake-up left from an earlier wait
            _waiters[i].sem.wait_nonblocking();
            return i;
        }
    }
    return -1;
}

// wake everyone waiting; call with _sem held
void AP_Mission_FileBackend::signal_waiters() const
{
    for (uint8_t i = 0; i < WAITER_MAX; i++) {
        if (_waiters[i].used) {
            _waiters[i].sem.signal();
        }
    }
}

// wait until the IO thread has done something, or the deadline
// false if the whole wait passed without a wake-up
bool AP_Mission_FileBackend::wait_for_service(int8_t slot, uint32_t deadline_ms) const
{
    const int32_t left_ms = int32_t(deadline_ms - AP_HAL::millis());
    if (left_ms <= 0) {
        return false;
    }
    if (slot < 0) {
        // no slot free: look again shortly
        hal.scheduler->delay_microseconds(500);
        return true;
    }
    return _waiters[slot].sem.wait(uint32_t(left_ms) * 1000U);
}

// copy within one page, loading it first if it is not in the cache
bool AP_Mission_FileBackend::access(uint32_t number, uint32_t in_page, uint32_t chunk, const uint8_t *src, uint8_t *dst) const
{
    const uint32_t start_ms = AP_HAL::millis();
    const uint32_t start_us = AP_HAL::micros();
    bool missed = false;
    bool tried_inline = false;
    bool expired = false;
    bool ok = false;
    int8_t slot = -1;
    for (;;) {
        {
            WITH_SEMAPHORE(_sem);
            Page *p = find(number);
            if (p != nullptr) {
                if (src != nullptr) {
                    memcpy(&p->data[in_page], src, chunk);
                    p->dirty = true;
                    p->version++;
                    _write_gen++;
                    _last_write_ms = _now_ms;
                    _needs_sync = true;
                } else {
                    memcpy(dst, &p->data[in_page], chunk);
                }
                p->last_use = ++_use_counter;
                if (missed) {
                    const uint32_t us = AP_HAL::micros() - start_us;
                    _stats.total_wait_us += us;
                    _stats.max_wait_us = MAX(_stats.max_wait_us, us);
                } else {
                    _stats.hits++;
                }
                // ask for the next page once this one is half used
                const uint32_t next = number + 1;
                if (in_page + chunk >= PAGE_SIZE / 2 && next * PAGE_SIZE < _size && find(next) == nullptr) {
                    _readahead = next;
                }
                ok = true;
                break;
            }
            if (!missed) {
                missed = true;
                _stats.misses++;
            }
            add_want(number);
            if (!_inline && slot < 0) {
                // registered before _sem is released, so a load that
                // completes now still wakes us
                slot = acquire_waiter();
            }
        }
        if (_inline) {
            if (tried_inline) {
                break;
            }
            tried_inline = true;
            const_cast<AP_Mission_FileBackend *>(this)->service(AP_HAL::millis());
            continue;
        }
        if (expired || int32_t(start_ms + _timeout_ms - AP_HAL::millis()) <= 0) {
            WITH_SEMAPHORE(_sem);
            _stats.timeouts++;
            break;
        }
        // a wait that ran its full time also ends the call, whatever the clock says
        expired = !wait_for_service(slot, start_ms + _timeout_ms);
    }
    if (slot >= 0) {
        WITH_SEMAPHORE(_sem);
        _waiters[slot].used = false;
    }
    return ok;
}

bool AP_Mission_FileBackend::read(uint32_t offset, void *dst, size_t n) const
{
    if (_pages == nullptr || offset > _size || n > _size - offset) {
        return false;
    }
    uint8_t *out = (uint8_t *)dst;
    while (n > 0) {
        const uint32_t in_page = offset % PAGE_SIZE;
        const uint32_t chunk = MIN(uint32_t(n), PAGE_SIZE - in_page);
        if (!access(offset / PAGE_SIZE, in_page, chunk, nullptr, out)) {
            return false;
        }
        out += chunk;
        offset += chunk;
        n -= chunk;
    }
    return true;
}

bool AP_Mission_FileBackend::write(uint32_t offset, const void *src, size_t n)
{
    if (_pages == nullptr || offset > _size || n > _size - offset) {
        return false;
    }
    const uint8_t *in = (const uint8_t *)src;
    while (n > 0) {
        const uint32_t in_page = offset % PAGE_SIZE;
        const uint32_t chunk = MIN(uint32_t(n), PAGE_SIZE - in_page);
        if (!access(offset / PAGE_SIZE, in_page, chunk, in, nullptr)) {
            return false;
        }
        in += chunk;
        offset += chunk;
        n -= chunk;
    }
    return true;
}

bool AP_Mission_FileBackend::flush()
{
    if (_pages == nullptr) {
        return false;
    }
    const uint32_t start_ms = AP_HAL::millis();
    uint32_t target;
    uint32_t fails;
    {
        WITH_SEMAPHORE(_sem);
        target = _write_gen;
        fails = _fail_count;
    }
    int8_t slot = -1;
    bool expired = false;
    bool ok = false;
    for (;;) {
        {
            WITH_SEMAPHORE(_sem);
            if (int32_t(_durable_gen - target) >= 0) {
                ok = true;
                break;
            }
            if (_fail_count != fails) {
                break;
            }
            _flush_requested = true;
            if (!_inline && slot < 0) {
                slot = acquire_waiter();
            }
        }
        if (_inline) {
            service(AP_HAL::millis());
            continue;
        }
        if (expired || int32_t(start_ms + _timeout_ms - AP_HAL::millis()) <= 0) {
            break;
        }
        expired = !wait_for_service(slot, start_ms + _timeout_ms);
    }
    WITH_SEMAPHORE(_sem);
    _flush_requested = false;
    if (slot >= 0) {
        _waiters[slot].used = false;
    }
    return ok;
}

void AP_Mission_FileBackend::note_failure(bool failed)
{
    WITH_SEMAPHORE(_sem);
    _io_failed = failed;
    if (failed) {
        _last_fail_ms = _now_ms;
        _fail_count++;
    }
}

// pick a page to reuse: empty, else least recently used clean, else (if
// allowed) least recently used dirty
AP_Mission_FileBackend::Page *AP_Mission_FileBackend::choose_victim(bool allow_dirty, bool spare_newest)
{
    WITH_SEMAPHORE(_sem);
    Page *newest = nullptr;
    if (spare_newest) {
        for (uint8_t i = 0; i < _num_pages; i++) {
            Page &p = _pages[i];
            if (p.number != NO_PAGE && (newest == nullptr || int32_t(p.last_use - newest->last_use) > 0)) {
                newest = &p;
            }
        }
    }
    Page *best = nullptr;
    for (uint8_t i = 0; i < _num_pages; i++) {
        Page &p = _pages[i];
        if (p.number == NO_PAGE) {
            return &p;
        }
        if (&p == newest || (p.dirty && !allow_dirty)) {
            continue;
        }
        if (best == nullptr ||
            (best->dirty && !p.dirty) ||
            (best->dirty == p.dirty && int32_t(best->last_use - p.last_use) > 0)) {
            best = &p;
        }
    }
    return best;
}

// write a dirty page out from a copy, so callers can keep editing it
bool AP_Mission_FileBackend::write_out(Page &p)
{
    uint32_t number;
    uint32_t version;
    {
        WITH_SEMAPHORE(_sem);
        if (!p.dirty || p.number == NO_PAGE) {
            return true;
        }
        number = p.number;
        version = p.version;
        memcpy(_bounce, p.data, page_length(number));
    }
    const bool ok = _io.write(number * PAGE_SIZE, _bounce, page_length(number));
    {
        WITH_SEMAPHORE(_sem);
        if (ok && p.number == number && p.version == version) {
            p.dirty = false;
        }
    }
    note_failure(!ok);
    return ok;
}

bool AP_Mission_FileBackend::load_page(uint32_t number, bool readahead)
{
    if (number * PAGE_SIZE >= _size) {
        // not a page of this file
        return false;
    }
    Page *victim;
    for (;;) {
        victim = choose_victim(!readahead, readahead);
        if (victim == nullptr) {
            return false;
        }
        bool dirty;
        {
            WITH_SEMAPHORE(_sem);
            dirty = victim->number != NO_PAGE && victim->dirty;
            if (!dirty) {
                // not found by callers while it loads
                victim->number = NO_PAGE;
                break;
            }
        }
        if (!write_out(*victim)) {
            return false;
        }
    }
    const bool ok = _io.read(number * PAGE_SIZE, victim->data, page_length(number));
    {
        WITH_SEMAPHORE(_sem);
        if (ok) {
            victim->number = number;
            victim->dirty = false;
            victim->version = 0;
            victim->last_use = readahead ? _use_counter - 1 : ++_use_counter;
            if (readahead) {
                _stats.readaheads++;
            }
        }
    }
    note_failure(!ok);
    return ok;
}

bool AP_Mission_FileBackend::load_wanted()
{
    uint32_t number = NO_PAGE;
    {
        WITH_SEMAPHORE(_sem);
        while (_num_wanted > 0 && number == NO_PAGE) {
            const uint32_t w = _want[0];
            memmove(&_want[0], &_want[1], (_num_wanted - 1) * sizeof(_want[0]));
            _num_wanted--;
            if (find(w) == nullptr) {
                number = w;
            }
        }
    }
    if (number == NO_PAGE) {
        return false;
    }
    const bool ok = load_page(number, false);
    if (ok && _last_wanted != NO_PAGE && number == _last_wanted + 1 && (number + 1) * PAGE_SIZE < _size) {
        // a forward scan: have the next page ready
        WITH_SEMAPHORE(_sem);
        _readahead = number + 1;
    }
    _last_wanted = number;
    return true;
}

bool AP_Mission_FileBackend::write_out_lowest(uint32_t now_ms, bool force)
{
    Page *lowest = nullptr;
    bool failed;
    uint32_t last_write_ms;
    uint32_t last_fail_ms;
    {
        WITH_SEMAPHORE(_sem);
        for (uint8_t i = 0; i < _num_pages; i++) {
            Page &p = _pages[i];
            if (p.number != NO_PAGE && p.dirty && (lowest == nullptr || p.number < lowest->number)) {
                lowest = &p;
            }
        }
        failed = _io_failed;
        last_write_ms = _last_write_ms;
        last_fail_ms = _last_fail_ms;
    }
    if (lowest == nullptr) {
        return false;
    }
    if (!force && (now_ms - last_write_ms < AP_MISSION_WRITEBACK_IDLE_MS || (failed && now_ms - last_fail_ms < 2000U))) {
        return false;
    }
    return write_out(*lowest);
}

void AP_Mission_FileBackend::service(uint32_t now_ms)
{
    if (_pages == nullptr) {
        return;
    }
    WITH_SEMAPHORE(_service_sem);
    _now_ms = now_ms;

    bool worked = false;
    while (load_wanted()) {
        worked = true;
        WITH_SEMAPHORE(_sem);
        signal_waiters();
    }

    bool force;
    {
        WITH_SEMAPHORE(_sem);
        force = _flush_requested;
    }
    while (write_out_lowest(now_ms, force)) {
        worked = true;
    }

    bool need_sync;
    uint32_t sync_gen = 0;
    {
        WITH_SEMAPHORE(_sem);
        need_sync = _needs_sync && !any_dirty();
        if (need_sync && !force && _io_failed && now_ms - _last_fail_ms < 2000U) {
            need_sync = false;
        }
        if (need_sync) {
            _needs_sync = false;
            // every write so far is in the file, the sync makes them durable
            sync_gen = _write_gen;
        }
    }
    if (need_sync) {
        worked = true;
        if (_io.sync()) {
            WITH_SEMAPHORE(_sem);
            _durable_gen = sync_gen;
            _io_failed = false;
        } else {
            WITH_SEMAPHORE(_sem);
            _needs_sync = true;
            _io_failed = true;
            _last_fail_ms = now_ms;
            _fail_count++;
        }
    }

    uint32_t ahead;
    {
        WITH_SEMAPHORE(_sem);
        ahead = _readahead;
        _readahead = NO_PAGE;
        if (ahead != NO_PAGE && find(ahead) != nullptr) {
            ahead = NO_PAGE;
        }
    }
    if (ahead != NO_PAGE && load_page(ahead, true)) {
        worked = true;
    }

    if (worked) {
        WITH_SEMAPHORE(_sem);
        signal_waiters();
    }
}
