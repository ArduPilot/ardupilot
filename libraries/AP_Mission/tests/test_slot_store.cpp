#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Mission/AP_Mission_SlotStore.h>
#include <stdlib.h>
#include <string.h>
#include <memory>
#include <vector>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using Store = AP_Mission_SlotStore;

// storage in RAM, which fails the test on any access past its end
class RamStorage : public Store::Storage {
public:
    // size bytes of storage, filled with junk
    explicit RamStorage(uint16_t size) : bytes(size, 0xAA) {}
    // read n bytes from offset src into dst
    bool read_block(void *dst, uint16_t src, size_t n) const override {
        if (src + n > bytes.size()) {
            ADD_FAILURE() << "read past end of storage";
            return false;
        }
        memcpy(dst, &bytes[src], n);
        return true;
    }
    // write n bytes from src to offset dst
    bool write_block(uint16_t dst, const void *src, size_t n) override {
        if (dst + n > bytes.size()) {
            ADD_FAILURE() << "write past end of storage";
            return false;
        }
        memcpy(&bytes[dst], src, n);
        return true;
    }
    std::vector<uint8_t> bytes;
};

// stores live on the heap: like the rest of ArduPilot they rely on
// new returning zeroed memory

// the store starts part-way into the storage, as in AP_Mission
static constexpr uint16_t START = 4;

// an empty store with room for area_size bytes of slots, and the storage
// it lives in
struct Fixture {
    // the END marker needs one more byte than the slots
    explicit Fixture(uint16_t area_size) :
        storage(START + area_size + 1),
        store(storage, nullptr) {
        store.set_area(START, START + area_size + 1);
        store.format();
    }
    RamStorage storage;
    Store store;

    // a fresh store over the same bytes, as after a reboot
    Store::ScanResult rescan(Store &other, Store::Metrics &m) {
        other.set_area(START, storage.bytes.size());
        return other.scan(m);
    }
};

// make a payload of len bytes, with contents which depend on seed
static std::vector<uint8_t> payload(uint8_t len, uint8_t seed)
{
    std::vector<uint8_t> p(len);
    for (uint8_t i = 0; i < len; i++) {
        p[i] = seed + i * 7 + 1;
    }
    return p;
}

// check that item n has this type and payload, and that its slack is zero
static void expect_item(const Store &store, uint16_t n, uint8_t type, const std::vector<uint8_t> &p)
{
    uint8_t got_type = 0;
    uint8_t buf[255];
    uint8_t cap = 0;
    ASSERT_TRUE(store.read(n, got_type, buf, sizeof(buf), cap)) << "item " << n;
    EXPECT_EQ(got_type, type) << "item " << n;
    ASSERT_GE(cap, p.size()) << "item " << n;
    EXPECT_EQ(memcmp(buf, p.data(), p.size()), 0) << "item " << n;
    for (uint16_t i = p.size(); i < cap; i++) {
        EXPECT_EQ(buf[i], 0) << "slack not zeroed, item " << n;
    }
}

// return the store's current metrics
static Store::Metrics metrics(const Store &store)
{
    Store::Metrics m;
    store.get_metrics(m);
    return m;
}

TEST(SlotStore, AppendRead)
{
    std::unique_ptr<Fixture> fp{new Fixture(100)};
    Fixture &f = *fp;
    EXPECT_EQ(f.store.count(), 0);
    EXPECT_EQ(f.store.tail_free(), 100);

    const auto a = payload(0, 1);
    const auto b = payload(5, 2);
    const auto c = payload(12, 3);
    EXPECT_EQ(f.store.append(0x10, a.data(), a.size()), Store::Result::OK);
    EXPECT_EQ(f.store.append(0x11, b.data(), b.size()), Store::Result::OK);
    EXPECT_EQ(f.store.append(0x12, c.data(), c.size()), Store::Result::OK);
    EXPECT_EQ(f.store.count(), 3);
    // an empty payload still gets the minimum capacity of 2
    EXPECT_EQ(f.store.tail_free(), 100 - (2+2) - (2+5) - (2+12));

    expect_item(f.store, 0, 0x10, a);
    expect_item(f.store, 1, 0x11, b);
    expect_item(f.store, 2, 0x12, c);

    uint8_t type, cap, buf[4];
    EXPECT_FALSE(f.store.read(3, type, buf, sizeof(buf), cap));

    // reserved types are not item codes
    EXPECT_EQ(f.store.append(Store::TYPE_FREE, a.data(), 0), Store::Result::BAD_ARGUMENT);
    EXPECT_EQ(f.store.append(Store::TYPE_DETACHED, a.data(), 0), Store::Result::BAD_ARGUMENT);
}

TEST(SlotStore, GrowLastSlotInPlace)
{
    std::unique_ptr<Fixture> fp{new Fixture(100)};
    Fixture &f = *fp;
    const auto a = payload(4, 1);
    const auto big = payload(20, 2);
    ASSERT_EQ(f.store.append(0x10, a.data(), a.size()), Store::Result::OK);
    ASSERT_EQ(f.store.replace(0, 0x11, big.data(), big.size()), Store::Result::OK);
    expect_item(f.store, 0, 0x11, big);
    EXPECT_EQ(metrics(f.store).indirect, 0);
    EXPECT_EQ(f.store.tail_free(), 100 - (2+20));
}

TEST(SlotStore, GrowThenShrinkBackRemovesIndirection)
{
    std::unique_ptr<Fixture> fp{new Fixture(100)};
    Fixture &f = *fp;
    const auto small = payload(4, 1);
    const auto big = payload(10, 2);
    for (uint8_t i = 0; i < 3; i++) {
        ASSERT_EQ(f.store.append(0x10+i, small.data(), small.size()), Store::Result::OK);
    }
    const uint16_t tail_before = f.store.tail_free();

    ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
    expect_item(f.store, 0, 0x20, big);
    expect_item(f.store, 1, 0x11, small);
    EXPECT_EQ(metrics(f.store).indirect, 1);
    // DETACHED slot: header, item code, payload
    EXPECT_EQ(f.store.tail_free(), tail_before - (2+1+10));

    // grow again: the target is last, so it grows in place
    const auto bigger = payload(30, 3);
    ASSERT_EQ(f.store.replace(0, 0x21, bigger.data(), bigger.size()), Store::Result::OK);
    expect_item(f.store, 0, 0x21, bigger);
    EXPECT_EQ(metrics(f.store).indirect, 1);

    // shrink to fit the primary: the stub and target go away
    const auto smaller = payload(3, 4);
    ASSERT_EQ(f.store.replace(0, 0x22, smaller.data(), smaller.size()), Store::Result::OK);
    expect_item(f.store, 0, 0x22, smaller);
    EXPECT_EQ(metrics(f.store).indirect, 0);
    EXPECT_EQ(f.store.tail_free(), tail_before);
}

TEST(SlotStore, FirstFitReusesFreedTarget)
{
    std::unique_ptr<Fixture> fp{new Fixture(200)};
    Fixture &f = *fp;
    const auto small = payload(4, 1);
    const auto big = payload(20, 2);
    for (uint8_t i = 0; i < 3; i++) {
        ASSERT_EQ(f.store.append(0x10+i, small.data(), small.size()), Store::Result::OK);
    }
    ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
    // an append after the target keeps the target from being the tail
    ASSERT_EQ(f.store.append(0x13, small.data(), small.size()), Store::Result::OK);
    ASSERT_EQ(f.store.replace(0, 0x21, small.data(), small.size()), Store::Result::OK);
    EXPECT_EQ(metrics(f.store).indirect, 0);

    // the freed target is a hole; the next move goes there, not to END
    const uint16_t tail = f.store.tail_free();
    const auto mid = payload(15, 3);
    ASSERT_EQ(f.store.replace(1, 0x22, mid.data(), mid.size()), Store::Result::OK);
    EXPECT_EQ(f.store.tail_free(), tail);
    EXPECT_EQ(metrics(f.store).indirect, 1);
    expect_item(f.store, 0, 0x21, small);
    expect_item(f.store, 1, 0x22, mid);
    expect_item(f.store, 2, 0x12, small);
    expect_item(f.store, 3, 0x13, small);
}

TEST(SlotStore, TruncateFreesTargetsAndReclaimsTail)
{
    std::unique_ptr<Fixture> fp{new Fixture(200)};
    Fixture &f = *fp;
    const auto small = payload(4, 1);
    const auto big = payload(20, 2);
    for (uint8_t i = 0; i < 5; i++) {
        ASSERT_EQ(f.store.append(0x10+i, small.data(), small.size()), Store::Result::OK);
    }
    ASSERT_EQ(f.store.replace(3, 0x20, big.data(), big.size()), Store::Result::OK);
    f.store.truncate(2);
    EXPECT_EQ(f.store.count(), 2);
    EXPECT_EQ(f.store.tail_free(), 200 - 2*(2+4));
    const auto m = metrics(f.store);
    EXPECT_EQ(m.indirect, 0);
    EXPECT_EQ(m.waste, 0);

    // truncating to 0 empties the store
    f.store.truncate(0);
    EXPECT_EQ(f.store.count(), 0);
    EXPECT_EQ(f.store.tail_free(), 200);
}

TEST(SlotStore, TruncateKeepsTargetsOfEarlierItems)
{
    std::unique_ptr<Fixture> fp{new Fixture(200)};
    Fixture &f = *fp;
    const auto small = payload(4, 1);
    const auto big = payload(20, 2);
    for (uint8_t i = 0; i < 4; i++) {
        ASSERT_EQ(f.store.append(0x10+i, small.data(), small.size()), Store::Result::OK);
    }
    // item 0's target lands after item 3
    ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
    f.store.truncate(1);
    EXPECT_EQ(f.store.count(), 1);
    expect_item(f.store, 0, 0x20, big);
}

TEST(SlotStore, NoSpaceLeavesItemIntact)
{
    std::unique_ptr<Fixture> fp{new Fixture(30)};
    Fixture &f = *fp;
    const auto a = payload(8, 1);
    const auto b = payload(8, 2);
    ASSERT_EQ(f.store.append(0x10, a.data(), a.size()), Store::Result::OK);
    ASSERT_EQ(f.store.append(0x11, b.data(), b.size()), Store::Result::OK);
    // 30 - 20 = 10 bytes left; a 9-byte payload needs 2+1+9 as a target
    const auto c = payload(9, 3);
    EXPECT_EQ(f.store.replace(0, 0x12, c.data(), c.size()), Store::Result::NO_SPACE);
    expect_item(f.store, 0, 0x10, a);
    expect_item(f.store, 1, 0x11, b);
    EXPECT_EQ(f.store.append(0x13, c.data(), c.size()), Store::Result::NO_SPACE);
    EXPECT_EQ(f.store.count(), 2);
    // but the last item can grow into the tail
    const auto d = payload(18, 4);
    EXPECT_EQ(f.store.replace(1, 0x14, d.data(), d.size()), Store::Result::OK);
    expect_item(f.store, 1, 0x14, d);
    EXPECT_EQ(f.store.tail_free(), 0);

    // a full area scans
    std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
    Store &other = *otherp;
    Store::Metrics m;
    ASSERT_EQ(f.rescan(other, m), Store::ScanResult::OK);
    EXPECT_EQ(other.count(), 2);
    expect_item(other, 1, 0x14, d);
}

TEST(SlotStore, ScanRebuildsIndex)
{
    std::unique_ptr<Fixture> fp{new Fixture(1000)};
    Fixture &f = *fp;
    std::vector<std::vector<uint8_t>> items;
    for (uint8_t i = 0; i < 60; i++) {
        items.push_back(payload(i % 13, i));
        ASSERT_EQ(f.store.append(0x10 + i, items.back().data(), items.back().size()), Store::Result::OK);
    }
    items[5] = payload(40, 99);
    ASSERT_EQ(f.store.replace(5, 0x10+5, items[5].data(), items[5].size()), Store::Result::OK);

    std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};

    Store &other = *otherp;
    Store::Metrics m;
    ASSERT_EQ(f.rescan(other, m), Store::ScanResult::OK);
    EXPECT_EQ(m.items, 60);
    EXPECT_EQ(m.indirect, 1);
    EXPECT_EQ(m.orphans, 0);
    ASSERT_EQ(other.count(), 60);
    for (uint8_t i = 0; i < 60; i++) {
        expect_item(other, i, 0x10 + i, items[i]);
    }
}

TEST(SlotStore, OrphanTargetIsFreed)
{
    std::unique_ptr<Fixture> fp{new Fixture(100)};
    Fixture &f = *fp;
    const auto small = payload(4, 1);
    const auto big = payload(20, 2);
    ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
    ASSERT_EQ(f.store.append(0x11, small.data(), small.size()), Store::Result::OK);
    ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
    const uint16_t target = START + 2*(2+4);
    ASSERT_EQ(f.storage.bytes[target], uint8_t(Store::TYPE_DETACHED));
    ASSERT_EQ(f.store.replace(0, 0x21, small.data(), small.size()), Store::Result::OK);

    // power lost before the target's FREE marker reached storage, but
    // after its slots were reclaimed into the tail
    f.storage.bytes[target] = Store::TYPE_DETACHED;
    f.storage.bytes[target+1] = 21;

    std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};

    Store &other = *otherp;
    Store::Metrics m;
    ASSERT_EQ(f.rescan(other, m), Store::ScanResult::OK);
    EXPECT_EQ(m.orphans, 1);
    EXPECT_EQ(m.indirect, 0);
    EXPECT_EQ(other.count(), 2);
    EXPECT_EQ(other.tail_free(), 100 - 2*(2+4));
    expect_item(other, 0, 0x21, small);
}

// max_items() items of the smallest size fit, and no more
TEST(SlotStore, MaxItemsFit)
{
    const auto p = payload(Store::MIN_PRIMARY_CAPACITY, 1);
    for (uint16_t size = 1; size <= 50; size++) {
        RamStorage storage(START + size);
        std::unique_ptr<Store> storep{new Store(storage, nullptr)};
        Store &store = *storep;
        store.set_area(START, START + size);
        store.format();
        const uint16_t max = store.max_items();
        for (uint16_t i = 0; i < max; i++) {
            ASSERT_EQ(store.append(0x10, p.data(), p.size()), Store::Result::OK) << "size " << size << " item " << i;
        }
        EXPECT_EQ(store.append(0x10, p.data(), p.size()), Store::Result::NO_SPACE) << "size " << size;
    }
}

// the area can change size, e.g. when BRD_SD_MISSION is changed. All the
// items must be found, or the sequence rejected; never just some of them
TEST(SlotStore, AreaChangesSize)
{
    const uint16_t area = 60;
    std::unique_ptr<Fixture> fp{new Fixture(area)};
    Fixture &f = *fp;
    const auto p = payload(10, 1);
    for (uint8_t i = 0; i < 5; i++) {
        ASSERT_EQ(f.store.append(0x10 + i, p.data(), p.size()), Store::Result::OK);
    }
    EXPECT_EQ(f.store.tail_free(), 0);

    std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
    Store &other = *otherp;
    Store::Metrics m;

    // smaller, including sizes which end exactly between two items
    for (uint16_t size = 1; size <= area; size++) {
        other.set_area(START, START + size);
        EXPECT_EQ(other.scan(m), Store::ScanResult::CORRUPT) << "size " << size;
    }

    // bigger, with what looks like another item after the old end
    const std::vector<uint8_t> stale { 0x20, 2, 1, 2, Store::TYPE_END };
    f.storage.bytes.insert(f.storage.bytes.end(), stale.begin(), stale.end());
    ASSERT_EQ(f.rescan(other, m), Store::ScanResult::OK);
    EXPECT_EQ(other.count(), 5);
    EXPECT_EQ(other.tail_free(), stale.size());
}

TEST(SlotStore, CorruptSequencesAreRejected)
{
    const auto small = payload(4, 1);
    const auto big = payload(20, 2);

    {
        // a slot running past the end of the area
        std::unique_ptr<Fixture> fp{new Fixture(50)};
        Fixture &f = *fp;
        ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
        f.storage.bytes[START+1] = 200;
        std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
        Store &other = *otherp;
        Store::Metrics m;
        EXPECT_EQ(f.rescan(other, m), Store::ScanResult::CORRUPT);
    }
    {
        // a stub pointing at an item slot
        std::unique_ptr<Fixture> fp{new Fixture(100)};
        Fixture &f = *fp;
        ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.append(0x11, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
        const uint16_t item1 = START + (2+4);
        f.storage.bytes[START+2] = item1 & 0xFF;
        f.storage.bytes[START+3] = item1 >> 8;
        std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
        Store &other = *otherp;
        Store::Metrics m;
        EXPECT_EQ(f.rescan(other, m), Store::ScanResult::CORRUPT);
    }
    {
        // two stubs pointing at one target
        std::unique_ptr<Fixture> fp{new Fixture(100)};
        Fixture &f = *fp;
        ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.append(0x11, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.append(0x12, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
        ASSERT_EQ(f.store.replace(1, 0x21, big.data(), big.size()), Store::Result::OK);
        const uint16_t item1 = START + (2+4);
        f.storage.bytes[item1+2] = f.storage.bytes[START+2];
        f.storage.bytes[item1+3] = f.storage.bytes[START+3];
        std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
        Store &other = *otherp;
        Store::Metrics m;
        EXPECT_EQ(f.rescan(other, m), Store::ScanResult::CORRUPT);
    }
    {
        // a stub pointing into the middle of its target
        std::unique_ptr<Fixture> fp{new Fixture(100)};
        Fixture &f = *fp;
        ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.append(0x11, small.data(), small.size()), Store::Result::OK);
        ASSERT_EQ(f.store.replace(0, 0x20, big.data(), big.size()), Store::Result::OK);
        f.storage.bytes[START+2] += 3;
        std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
        Store &other = *otherp;
        Store::Metrics m;
        EXPECT_EQ(f.rescan(other, m), Store::ScanResult::CORRUPT);
    }
    {
        // a primary too small to become a stub
        std::unique_ptr<Fixture> fp{new Fixture(50)};
        Fixture &f = *fp;
        ASSERT_EQ(f.store.append(0x10, small.data(), small.size()), Store::Result::OK);
        f.storage.bytes[START+1] = 1;
        f.storage.bytes[START+3] = Store::TYPE_END;
        std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};
        Store &other = *otherp;
        Store::Metrics m;
        EXPECT_EQ(f.rescan(other, m), Store::ScanResult::CORRUPT);
    }
}

// payload sizes for the metrics tests
static int16_t test_payload_size(uint8_t code)
{
    // codes 0x10 onwards: payload size is code - 0x10
    return code >= 0x10 ? code - 0x10 : -1;
}

TEST(SlotStore, Metrics)
{
    RamStorage storage(START + 101);
    std::unique_ptr<Store> storep{new Store(storage, test_payload_size)};
    Store &store = *storep;
    store.set_area(START, START + 101);
    store.format();

    const auto p4 = payload(4, 1);
    const auto p12 = payload(12, 2);
    ASSERT_EQ(store.append(0x14, p4.data(), p4.size()), Store::Result::OK);
    ASSERT_EQ(store.append(0x14, p4.data(), p4.size()), Store::Result::OK);
    auto m = metrics(store);
    EXPECT_EQ(m.items, 2);
    EXPECT_EQ(m.used, 12);
    EXPECT_EQ(m.waste, 0);
    EXPECT_EQ(m.free, 88);
    EXPECT_EQ(m.frag_pct, 0);

    // shrink item 1: 2 bytes of slack
    const auto p2 = payload(2, 3);
    ASSERT_EQ(store.replace(1, 0x12, p2.data(), p2.size()), Store::Result::OK);
    m = metrics(store);
    EXPECT_EQ(m.used, 6 + 4);
    EXPECT_EQ(m.waste, 2);

    // move item 0 out: a 6-byte stub, plus the target's code byte
    ASSERT_EQ(store.replace(0, 0x1C, p12.data(), p12.size()), Store::Result::OK);
    m = metrics(store);
    EXPECT_EQ(m.indirect, 1);
    EXPECT_EQ(m.used, 4 + (2+12));
    EXPECT_EQ(m.waste, 2 + 6 + 1);
    EXPECT_EQ(m.used + m.waste + m.free, 100);
    EXPECT_EQ(m.frag_pct, 9 * 100 / 27);
}

TEST(SlotStore, MinimumCapacityIsNotWaste)
{
    RamStorage storage(START + 101);
    std::unique_ptr<Store> storep{new Store(storage, test_payload_size)};
    Store &store = *storep;
    store.set_area(START, START + 101);
    store.format();

    // an empty payload still takes a 2-byte slot, so it can become a stub
    ASSERT_EQ(store.append(0x10, nullptr, 0), Store::Result::OK);
    const auto m = metrics(store);
    EXPECT_EQ(m.used, 4);
    EXPECT_EQ(m.waste, 0);
    EXPECT_EQ(m.frag_pct, 0);
}

/*
  random appends, replaces and truncates checked against a model of
  what the store should hold, with a rescan every so often
 */
TEST(SlotStore, RandomisedAgainstModel)
{
    srandom(12345);
    const uint16_t area = 700;
    std::unique_ptr<Fixture> fp{new Fixture(area)};
    Fixture &f = *fp;
    struct Item {
        uint8_t type;
        std::vector<uint8_t> payload;
    };
    std::vector<Item> model;
    uint32_t no_space = 0;
    uint32_t rescans = 0;
    uint16_t max_indirect = 0;
    uint32_t ops_with_holes = 0;

    std::unique_ptr<Store> otherp{new Store(f.storage, nullptr)};

    Store &other = *otherp;
    Store *store = &f.store;

    for (uint32_t op = 0; op < 20000; op++) {
        const uint8_t type = 1 + random() % 0xFC;
        const uint8_t len = random() % 50;
        const auto p = payload(len, random());
        const uint32_t r = random() % 100;
        if (r < 30) {
            const auto res = store->append(type, p.data(), p.size());
            if (res == Store::Result::OK) {
                model.push_back({type, p});
            } else {
                ASSERT_EQ(res, Store::Result::NO_SPACE);
                no_space++;
            }
        } else if (r < 90) {
            if (model.empty()) {
                continue;
            }
            const uint16_t n = random() % model.size();
            const auto res = store->replace(n, type, p.data(), p.size());
            if (res == Store::Result::OK) {
                model[n] = {type, p};
            } else {
                ASSERT_EQ(res, Store::Result::NO_SPACE);
                no_space++;
            }
        } else if (r < 93) {
            const uint16_t n = model.empty() ? 0 : random() % (model.size() + 1);
            store->truncate(n);
            if (n < model.size()) {
                model.resize(n);
            }
        } else {
            // reboot
            Store *next = (store == &f.store) ? &other : &f.store;
            Store::Metrics m;
            ASSERT_EQ(f.rescan(*next, m), Store::ScanResult::OK);
            EXPECT_EQ(m.orphans, 0);
            store = next;
            rescans++;
        }

        ASSERT_EQ(store->count(), model.size()) << "op " << op;
        for (uint16_t i = 0; i < model.size(); i++) {
            expect_item(*store, i, model[i].type, model[i].payload);
            if (HasFailure()) {
                FAIL() << "op " << op << " item " << i;
            }
        }
        const auto m = metrics(*store);
        ASSERT_EQ(m.used + m.waste + m.free, area) << "op " << op;
        if (m.indirect > max_indirect) {
            max_indirect = m.indirect;
        }
        // waste beyond the stubs is slack or FREE slots
        if (m.waste > 6 * m.indirect + 50) {
            ops_with_holes++;
        }
    }
    // the run must have exercised the full-store paths
    EXPECT_GT(no_space, 100U);
    EXPECT_GT(rescans, 100U);
    EXPECT_GT(max_indirect, 5U);
    EXPECT_GT(ops_with_holes, 1000U);
}

AP_GTEST_MAIN()
