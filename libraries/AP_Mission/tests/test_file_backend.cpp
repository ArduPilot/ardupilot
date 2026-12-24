#include <AP_gtest.h>

#include <AP_Mission/AP_Mission_FileBackend.h>
#include <AP_Mission/AP_Mission_Table.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <random>
#include <set>
#include <string.h>
#include <thread>
#include <vector>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

namespace {

constexpr uint32_t PAGE = AP_Mission_FileBackend::PAGE_SIZE;

// file held in memory, counting the operations the cache makes
class MemIO : public AP_Mission_PageIO {
public:
    explicit MemIO(uint32_t size) : bytes(size, 0) {}
    bool read(uint32_t offset, void *dst, uint32_t n) override {
        note_thread();
        reads.push_back(offset / PAGE);
        // a request outside the file, or of no bytes, is a bug in the caller
        if (n == 0 || offset >= bytes.size() || n > bytes.size() - offset) {
            invalid++;
            return false;
        }
        if (fail_reads) { return false; }
        memcpy(dst, &bytes[offset], n);
        return true;
    }
    bool write(uint32_t offset, const void *src, uint32_t n) override {
        note_thread();
        writes.push_back(offset / PAGE);
        if (fail_writes) { return false; }
        memcpy(&bytes[offset], src, n);
        return true;
    }
    bool sync() override {
        note_thread();
        syncs++;
        if (hold_sync) {
            in_sync = true;
            while (hold_sync) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        return !fail_syncs;
    }

    void note_thread() {
        std::lock_guard<std::mutex> g(lock);
        threads.insert(std::this_thread::get_id());
        if (delay_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        }
    }
    std::mutex lock;
    std::set<std::thread::id> threads;
    uint32_t delay_ms = 0;

    std::vector<uint8_t> bytes;
    std::vector<uint32_t> reads;
    std::vector<uint32_t> writes;
    uint32_t syncs = 0;
    bool fail_reads = false;
    bool fail_writes = false;
    bool fail_syncs = false;
    uint32_t invalid = 0;
    // sync() waits here, after setting in_sync, until hold_sync is cleared
    std::atomic<bool> hold_sync{false};
    std::atomic<bool> in_sync{false};
};

// single-threaded: callers run service() themselves
std::unique_ptr<AP_Mission_FileBackend> make(MemIO &io, uint8_t pages)
{
    std::unique_ptr<AP_Mission_FileBackend> b(new AP_Mission_FileBackend(io, io.bytes.size(), pages, true));
    EXPECT_TRUE(b->init());
    return b;
}

}

TEST(MissionFileBackend, ReadHitsAfterMiss)
{
    MemIO io(5 * PAGE);
    io.bytes[10] = 42;
    auto b = make(io, 2);
    uint8_t v = 0;
    ASSERT_TRUE(b->read(10, &v, 1));
    EXPECT_EQ(42, v);
    ASSERT_TRUE(b->read(11, &v, 1));
    EXPECT_EQ(1u, b->stats().misses);
    EXPECT_EQ(1u, b->stats().hits);
    EXPECT_EQ(1u, io.reads.size());
}

TEST(MissionFileBackend, StraddlesPages)
{
    MemIO io(3 * PAGE);
    auto b = make(io, 2);
    uint8_t in[20], out[20];
    for (int i = 0; i < 20; i++) { in[i] = i + 1; }
    ASSERT_TRUE(b->write(PAGE - 10, in, sizeof(in)));
    ASSERT_TRUE(b->read(PAGE - 10, out, sizeof(out)));
    EXPECT_EQ(0, memcmp(in, out, sizeof(in)));
    ASSERT_TRUE(b->flush());
    EXPECT_EQ(0, memcmp(in, &io.bytes[PAGE - 10], sizeof(in)));
}

TEST(MissionFileBackend, WriteBackOnlyOnFlush)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 7;
    ASSERT_TRUE(b->write(5, &v, 1));
    EXPECT_TRUE(io.writes.empty());
    EXPECT_EQ(0, io.bytes[5]);
    ASSERT_TRUE(b->flush());
    EXPECT_EQ(7, io.bytes[5]);
    EXPECT_EQ(1u, io.syncs);
    // nothing more to do
    ASSERT_TRUE(b->flush());
    EXPECT_EQ(1u, io.syncs);
}

TEST(MissionFileBackend, DiscardForgetsPagesChangedBehindTheCache)
{
    MemIO io(3 * PAGE);
    io.bytes[10] = 1;
    io.bytes[PAGE + 10] = 2;
    auto b = make(io, 3);
    uint8_t v = 0;
    ASSERT_TRUE(b->read(10, &v, 1));
    ASSERT_TRUE(b->read(PAGE + 10, &v, 1));
    // the file changes without the cache knowing
    io.bytes[10] = 11;
    io.bytes[PAGE + 10] = 12;
    ASSERT_TRUE(b->read(10, &v, 1));
    EXPECT_EQ(1, v);
    ASSERT_TRUE(b->discard());
    ASSERT_TRUE(b->read(10, &v, 1));
    EXPECT_EQ(11, v);
    ASSERT_TRUE(b->read(PAGE + 10, &v, 1));
    EXPECT_EQ(12, v);
    // pages with changes still to write are not thrown away
    const uint8_t w = 9;
    ASSERT_TRUE(b->write(20, &w, 1));
    EXPECT_FALSE(b->discard());
    ASSERT_TRUE(b->flush());
    EXPECT_TRUE(b->discard());
    EXPECT_EQ(9, io.bytes[20]);
}

TEST(MissionFileBackend, ReplacementPrefersCleanPage)
{
    MemIO io(4 * PAGE);
    auto b = make(io, 2);
    uint8_t v = 1;
    ASSERT_TRUE(b->write(0, &v, 1));        // page 0 dirty
    ASSERT_TRUE(b->read(PAGE, &v, 1));      // page 1 clean
    ASSERT_TRUE(b->read(2 * PAGE, &v, 1));  // must evict page 1
    EXPECT_TRUE(io.writes.empty());
}

TEST(MissionFileBackend, AllDirtyWritesOutOne)
{
    MemIO io(4 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 9;
    ASSERT_TRUE(b->write(0, &v, 1));
    ASSERT_TRUE(b->write(PAGE, &v, 1));
    uint8_t r;
    ASSERT_TRUE(b->read(2 * PAGE, &r, 1));
    ASSERT_EQ(1u, io.writes.size());
    // the least recently used page went out
    EXPECT_EQ(0u, io.writes[0]);
    EXPECT_EQ(9, io.bytes[0]);
}

TEST(MissionFileBackend, ReadFailureIsReturned)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    io.fail_reads = true;
    uint8_t v;
    EXPECT_FALSE(b->read(0, &v, 1));
    io.fail_reads = false;
    EXPECT_TRUE(b->read(0, &v, 1));
}

TEST(MissionFileBackend, WriteFailureKeepsPageDirty)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 3;
    ASSERT_TRUE(b->write(0, &v, 1));
    io.fail_writes = true;
    EXPECT_FALSE(b->flush());
    EXPECT_TRUE(b->io_failed());
    io.fail_writes = false;
    EXPECT_TRUE(b->flush());
    EXPECT_FALSE(b->io_failed());
    EXPECT_EQ(3, io.bytes[0]);
}

TEST(MissionFileBackend, SyncFailureIsRetried)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 3;
    ASSERT_TRUE(b->write(0, &v, 1));
    io.fail_syncs = true;
    EXPECT_FALSE(b->flush());
    io.fail_syncs = false;
    EXPECT_TRUE(b->flush());
    EXPECT_EQ(2u, io.syncs);
}

TEST(MissionFileBackend, OutOfRange)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    uint8_t v[4] {};
    EXPECT_FALSE(b->read(2 * PAGE - 2, v, 4));
    EXPECT_FALSE(b->write(2 * PAGE, v, 1));
    EXPECT_TRUE(b->read(2 * PAGE - 4, v, 4));
}

TEST(MissionFileBackend, ShortLastPage)
{
    MemIO io(PAGE + 100);
    io.bytes[PAGE + 99] = 5;
    auto b = make(io, 2);
    uint8_t v = 0;
    ASSERT_TRUE(b->read(PAGE + 99, &v, 1));
    EXPECT_EQ(5, v);
    v = 6;
    ASSERT_TRUE(b->write(PAGE + 99, &v, 1));
    ASSERT_TRUE(b->flush());
    EXPECT_EQ(6, io.bytes[PAGE + 99]);
}

TEST(MissionFileBackend, ServiceWritesThenSyncs)
{
    MemIO io(4 * PAGE);
    auto b = make(io, 4);
    const uint8_t v = 1;
    ASSERT_TRUE(b->write(2 * PAGE, &v, 1));
    ASSERT_TRUE(b->write(0, &v, 1));
    // lowest page first, and not before the file has been idle
    b->service(AP_MISSION_WRITEBACK_IDLE_MS - 1);
    EXPECT_TRUE(io.writes.empty());
    b->service(AP_MISSION_WRITEBACK_IDLE_MS);
    ASSERT_EQ(2u, io.writes.size());
    EXPECT_EQ(0u, io.writes[0]);
    EXPECT_EQ(2u, io.writes[1]);
    // the sync follows the write of the last dirty page
    EXPECT_EQ(1u, io.syncs);
    b->service(2000);
    EXPECT_EQ(1u, io.syncs);
}

// pages are held back while writes keep arriving, and go out soon after
// the last one
TEST(MissionFileBackend, WriteBackWaitsForIdle)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 1;
    // load the page first, so the misses do not run service() on the real clock
    uint8_t r;
    ASSERT_TRUE(b->read(0, &r, 1));
    constexpr uint32_t write_interval_ms = 50;
    static_assert(write_interval_ms < AP_MISSION_WRITEBACK_IDLE_MS, "writes must arrive faster than the idle time");
    uint32_t now = 1000;
    for (int i = 0; i < 50; i++) {
        b->service(now);
        ASSERT_TRUE(b->write(i, &v, 1));
        now += write_interval_ms;
    }
    b->service(now);
    EXPECT_TRUE(io.writes.empty());
    b->service(now + AP_MISSION_WRITEBACK_IDLE_MS);
    EXPECT_EQ(1u, io.writes.size());
    EXPECT_EQ(1u, io.syncs);
}

TEST(MissionFileBackend, ServiceBacksOffAfterFailure)
{
    MemIO io(2 * PAGE);
    auto b = make(io, 2);
    const uint8_t v = 1;
    ASSERT_TRUE(b->write(0, &v, 1));
    io.fail_writes = true;
    b->service(2000);
    EXPECT_EQ(1u, io.writes.size());
    b->service(2500);
    EXPECT_EQ(1u, io.writes.size());
    io.fail_writes = false;
    b->service(4500);
    EXPECT_EQ(2u, io.writes.size());
    EXPECT_FALSE(b->io_failed());
}

// a forward scan reads each page from the file once, and the background
// step has the next page ready before the scan gets there
TEST(MissionFileBackend, ReadAheadOnForwardScan)
{
    constexpr uint32_t pages = 8;
    MemIO io(pages * PAGE);
    auto b = make(io, 4);
    uint8_t v;
    uint32_t foreground_misses = 0;
    for (uint32_t off = 0; off < pages * PAGE; off += 15) {
        const uint32_t before = b->stats().misses;
        ASSERT_TRUE(b->read(off, &v, 1));
        foreground_misses += b->stats().misses - before;
        // the IO thread runs between items
        b->service(5000);
    }
    // only the first page is a miss for the reader
    EXPECT_EQ(1u, foreground_misses);
    EXPECT_EQ(pages, io.reads.size());
    EXPECT_EQ(pages - 1, b->stats().readaheads);
}

TEST(MissionFileBackend, ReadAheadDoesNotEvictDirtyPage)
{
    MemIO io(4 * PAGE);
    auto b = make(io, 2);
    const uint8_t w = 4;
    ASSERT_TRUE(b->write(0, &w, 1));        // page 0 dirty
    uint8_t v;
    ASSERT_TRUE(b->read(PAGE + 700, &v, 1)); // page 1, asks for page 2
    b->service(0);                        // too early to write page 0
    EXPECT_TRUE(io.writes.empty());
    EXPECT_EQ(0u, b->stats().readaheads);
    EXPECT_EQ(0, io.bytes[0]);
    ASSERT_TRUE(b->read(0, &v, 1));
    EXPECT_EQ(4, v);
}

// the extension table sits on the paged file and survives a reload
TEST(MissionFileBackend, TableOnFile)
{
    MemIO io(8 * PAGE);
    uint8_t record[15] {1, 2, 3};
    const uint8_t data[8] {9, 8, 7};
    {
        auto b = make(io, 2);
        AP_Mission_Table table(*b);
        table.load(0);
        ASSERT_TRUE(table.set(3, record, data, 1, 100));
        ASSERT_TRUE(b->flush());
    }
    auto b = make(io, 2);
    AP_Mission_Table table(*b);
    table.load(100);
    uint8_t found[16];
    uint8_t blocks = 0;
    ASSERT_EQ(AP_Mission_Table::Result::FOUND, table.find(3, record, found, blocks));
    EXPECT_EQ(1, blocks);
    EXPECT_EQ(8, found[1]);
}

// random reads and writes through a small cache agree with a flat copy
TEST(MissionFileBackend, RandomOperations)
{
    constexpr uint32_t size = 9 * PAGE + 300;
    MemIO io(size);
    std::vector<uint8_t> model(size, 0);
    auto b = make(io, 3);
    std::mt19937 rng(777);
    for (int step = 0; step < 20000; step++) {
        const uint32_t n = 1 + rng() % 40;
        const uint32_t off = rng() % (size - n);
        switch (rng() % 8) {
        case 0:
        case 1:
        case 2: {
            uint8_t data[40];
            for (uint32_t i = 0; i < n; i++) { data[i] = rng(); }
            ASSERT_TRUE(b->write(off, data, n));
            memcpy(&model[off], data, n);
            break;
        }
        case 3:
            ASSERT_TRUE(b->flush());
            break;
        case 4:
            b->service(100000 + step * 2000);
            break;
        default: {
            uint8_t data[40];
            ASSERT_TRUE(b->read(off, data, n));
            ASSERT_EQ(0, memcmp(data, &model[off], n)) << "step " << step;
            break;
        }
        }
    }
    ASSERT_TRUE(b->flush());
    EXPECT_EQ(model, io.bytes);
}

// the file is only ever called from the service thread, while other
// threads read and write through the cache
TEST(MissionFileBackend, OnlyServiceThreadTouchesFile)
{
    constexpr uint32_t region_pages = 8;
    constexpr int callers = 3;
    constexpr uint32_t size = callers * region_pages * PAGE;
    MemIO io(size);
    std::unique_ptr<AP_Mission_FileBackend> b(new AP_Mission_FileBackend(io, size, 3, false, 5000));
    ASSERT_TRUE(b->init());

    std::atomic<bool> stop{false};
    std::thread service([&]() {
        uint32_t now = 100000;
        while (!stop) {
            b->service(now);
            now += 2000;
            std::this_thread::sleep_for(std::chrono::microseconds(300));
        }
    });

    std::vector<std::vector<uint8_t>> model(callers, std::vector<uint8_t>(region_pages * PAGE, 0));
    std::atomic<int> failures{0};
    std::vector<std::thread> workers;
    for (int t = 0; t < callers; t++) {
        workers.emplace_back([&, t]() {
            std::mt19937 rng(100 + t);
            const uint32_t base = t * region_pages * PAGE;
            for (int step = 0; step < 1500; step++) {
                const uint32_t n = 1 + rng() % 30;
                const uint32_t off = rng() % (region_pages * PAGE - n);
                uint8_t data[30];
                if (rng() % 3 == 0) {
                    for (uint32_t i = 0; i < n; i++) { data[i] = rng(); }
                    if (!b->write(base + off, data, n)) { failures++; continue; }
                    memcpy(&model[t][off], data, n);
                } else {
                    if (!b->read(base + off, data, n)) { failures++; continue; }
                    if (memcmp(data, &model[t][off], n) != 0) { failures++; }
                }
            }
        });
    }
    for (auto &w : workers) { w.join(); }
    EXPECT_EQ(0, failures.load());
    EXPECT_TRUE(b->flush());
    stop = true;
    service.join();

    // exactly one thread, and not any of the callers, made file calls
    EXPECT_EQ(1u, io.threads.size());
    EXPECT_EQ(0u, io.threads.count(std::this_thread::get_id()));
    for (int t = 0; t < callers; t++) {
        EXPECT_EQ(0, memcmp(&io.bytes[t * region_pages * PAGE], model[t].data(), model[t].size()));
    }
    EXPECT_EQ(0u, b->stats().timeouts);
}

// a caller does not wait on a stalled file for longer than its timeout
TEST(MissionFileBackend, CallerWaitIsBounded)
{
    MemIO io(4 * PAGE);
    io.bytes[7] = 9;
    io.delay_ms = 600;
    std::unique_ptr<AP_Mission_FileBackend> b(new AP_Mission_FileBackend(io, io.bytes.size(), 2, false, 40));
    ASSERT_TRUE(b->init());

    std::atomic<bool> stop{false};
    std::thread service([&]() {
        while (!stop) {
            b->service(100000);
            std::this_thread::sleep_for(std::chrono::microseconds(300));
        }
    });

    uint8_t v = 0;
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(b->read(7, &v, 1));
    const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    EXPECT_LT(waited, 400);
    EXPECT_EQ(1u, b->stats().timeouts);

    // the page was still requested, so a later read finds it
    io.delay_ms = 0;
    bool ok = false;
    for (int i = 0; i < 100 && !ok; i++) {
        ok = b->read(7, &v, 1);
        if (!ok) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
    }
    EXPECT_TRUE(ok);
    EXPECT_EQ(9, v);
    stop = true;
    service.join();
}

// reading every page of a file must never ask the file for anything outside it
TEST(MissionFileBackend, ReadAheadStaysInsideTheFile)
{
    for (uint32_t kb : {7U, 8U, 65U, 80U}) {
        MemIO io(kb * 1024U);
        auto b = make(io, 4);
        uint8_t v;
        for (uint32_t offset = 0; offset < io.bytes.size(); offset += PAGE / 2) {
            ASSERT_TRUE(b->read(offset, &v, 1)) << kb << " KiB at " << offset;
        }
        ASSERT_TRUE(b->read(io.bytes.size() - 1, &v, 1)) << kb;
        EXPECT_EQ(0u, io.invalid) << kb << " KiB";
        EXPECT_FALSE(b->io_failed()) << kb << " KiB";
        EXPECT_TRUE(b->flush()) << kb << " KiB";
    }
}

namespace {

// a backend with its own service thread, and a sync that can be held
struct Threaded {
    explicit Threaded(uint32_t timeout_ms) : io(2 * PAGE), b(new AP_Mission_FileBackend(io, io.bytes.size(), 2, false, timeout_ms)) {
        EXPECT_TRUE(b->init());
    }
    ~Threaded() {
        io.hold_sync = false;
        stop = true;
        if (service.joinable()) { service.join(); }
    }
    void start_service() {
        service = std::thread([this]() {
            uint32_t now = 100000;
            while (!stop) {
                b->service(now);
                now += 2000;
                std::this_thread::sleep_for(std::chrono::microseconds(300));
            }
        });
    }
    // run flush() on another thread
    std::future<bool> flush_async() {
        return std::async(std::launch::async, [this]() { return b->flush(); });
    }
    MemIO io;
    std::unique_ptr<AP_Mission_FileBackend> b;
    std::atomic<bool> stop{false};
    std::thread service;
};

void wait_for(const std::atomic<bool> &flag)
{
    for (int i = 0; i < 2000 && !flag; i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(flag);
}

}  // namespace

// a flush that arrives while another sync is in progress must not report
// success until a sync covering its writes has succeeded
TEST(MissionFileBackend, FlushWaitsForSyncInProgress)
{
    Threaded t(5000);
    t.io.hold_sync = true;
    const uint8_t v = 5;
    t.start_service();
    ASSERT_TRUE(t.b->write(0, &v, 1));
    wait_for(t.io.in_sync);

    auto flushed = t.flush_async();
    EXPECT_EQ(std::future_status::timeout, flushed.wait_for(std::chrono::milliseconds(150)));
    t.io.hold_sync = false;
    EXPECT_TRUE(flushed.get());
    EXPECT_EQ(5, t.io.bytes[0]);
}

TEST(MissionFileBackend, FlushFailsWhenTheSyncInProgressFails)
{
    Threaded t(5000);
    t.io.hold_sync = true;
    t.io.fail_syncs = true;
    const uint8_t v = 5;
    t.start_service();
    ASSERT_TRUE(t.b->write(0, &v, 1));
    wait_for(t.io.in_sync);

    auto flushed = t.flush_async();
    EXPECT_EQ(std::future_status::timeout, flushed.wait_for(std::chrono::milliseconds(150)));
    t.io.hold_sync = false;
    EXPECT_FALSE(flushed.get());
    EXPECT_TRUE(t.b->io_failed());

    // and succeeds once the file works again
    t.io.fail_syncs = false;
    EXPECT_TRUE(t.b->flush());
    EXPECT_FALSE(t.b->io_failed());
}

TEST(MissionFileBackend, SeveralFlushersAllWait)
{
    Threaded t(5000);
    t.io.hold_sync = true;
    t.io.fail_syncs = true;
    const uint8_t v = 5;
    t.start_service();
    ASSERT_TRUE(t.b->write(0, &v, 1));
    wait_for(t.io.in_sync);

    auto first = t.flush_async();
    auto second = t.flush_async();
    EXPECT_EQ(std::future_status::timeout, first.wait_for(std::chrono::milliseconds(100)));
    EXPECT_EQ(std::future_status::timeout, second.wait_for(std::chrono::milliseconds(10)));
    t.io.hold_sync = false;
    EXPECT_FALSE(first.get());
    EXPECT_FALSE(second.get());
}

// a write made after a flush began is not part of that flush, but must be
// covered by the next one
TEST(MissionFileBackend, WriteDuringSyncNeedsItsOwnFlush)
{
    Threaded t(5000);
    t.io.hold_sync = true;
    const uint8_t a = 1;
    const uint8_t b = 2;
    t.start_service();
    ASSERT_TRUE(t.b->write(0, &a, 1));
    wait_for(t.io.in_sync);

    auto flushed = t.flush_async();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ASSERT_TRUE(t.b->write(1, &b, 1));
    t.io.hold_sync = false;
    EXPECT_TRUE(flushed.get());
    EXPECT_EQ(1, t.io.bytes[0]);

    t.io.in_sync = false;
    EXPECT_TRUE(t.b->flush());
    EXPECT_EQ(2, t.io.bytes[1]);
    EXPECT_EQ(2u, t.io.syncs);
}

TEST(MissionFileBackend, FlushTimesOutOnAStalledSync)
{
    Threaded t(200);
    t.io.hold_sync = true;
    const uint8_t v = 5;
    t.start_service();
    ASSERT_TRUE(t.b->write(0, &v, 1));
    wait_for(t.io.in_sync);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(t.b->flush());
    const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    EXPECT_LT(waited, 1000);
    t.io.hold_sync = false;
}

AP_GTEST_MAIN()
