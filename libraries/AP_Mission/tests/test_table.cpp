#include <AP_gtest.h>

#include <AP_Math/crc.h>
#include <AP_Mission/AP_Mission_Table.h>

#include <algorithm>
#include <map>
#include <random>
#include <string.h>
#include <vector>

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED

namespace {

class MemBackend : public AP_Mission_Backend {
public:
    explicit MemBackend(uint32_t size) : bytes(size, 0xFF) {}
    uint32_t size() const override { return bytes.size(); }
    bool read(uint32_t offset, void *dst, size_t n) const override {
        if (fail_all_reads) {
            return false;
        }
        if (fail_read && reads++ == fail_read - 1) {
            return false;
        }
        if (offset + n > bytes.size()) { return false; }
        memcpy(dst, &bytes[offset], n);
        return true;
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        writes++;
        if (fail_write && writes == fail_write) {
            return false;
        }
        if (torn_write && writes == torn_write) {
            // only the first half arrives
            memcpy(&bytes[offset], src, n / 2);
            return false;
        }
        if (offset + n > bytes.size()) { return false; }
        memcpy(&bytes[offset], src, n);
        return true;
    }
    void arm(uint32_t read_n, uint32_t write_n, uint32_t torn_n = 0) {
        fail_read = read_n;
        fail_write = write_n;
        torn_write = torn_n;
        reads = 0;
        writes = 0;
    }
    std::vector<uint8_t> bytes;
    uint32_t fail_read = 0;
    uint32_t fail_write = 0;
    uint32_t torn_write = 0;
    bool fail_all_reads = false;
    mutable uint32_t reads = 0;
    uint32_t writes = 0;
};

constexpr uint32_t SIZE = 1000;
constexpr uint32_t RECORDS_END = 4 + 15 * 26;

// stores the record of an item before its entry, as the mission storage does
class Table : public AP_Mission_Table {
public:
    explicit Table(MemBackend &_mem) : AP_Mission_Table(_mem), mem(_mem) {}
    bool set(uint16_t item, const uint8_t *record, const uint8_t *data, uint8_t blocks, uint32_t records_end) {
        if (fits(item, blocks, records_end)) {
            memcpy(&mem.bytes[4 + item * 15], record, 15);
        }
        return AP_Mission_Table::set(item, record, data, blocks, records_end);
    }
    bool remove(uint16_t item) {
        return discard(item, &mem.bytes[4 + item * 15]);
    }
private:
    MemBackend &mem;
};

struct Value {
    uint8_t record[15];
    uint8_t data[16];
    uint8_t blocks;
};

Value make_value(uint8_t seed, uint8_t blocks)
{
    Value v {};
    for (uint8_t i = 0; i < 15; i++) {
        v.record[i] = seed + i;
    }
    for (uint8_t i = 0; i < 16; i++) {
        v.data[i] = seed ^ (0x40 + i);
    }
    v.blocks = blocks;
    return v;
}

bool matches(const AP_Mission_Table &t, uint16_t item, const Value &v)
{
    uint8_t data[16] {};
    uint8_t blocks = 0;
    return t.find(item, v.record, data, blocks) == AP_Mission_Table::Result::FOUND &&
           blocks == v.blocks && memcmp(data, v.data, v.blocks * 8U) == 0;
}

bool absent(const AP_Mission_Table &t, uint16_t item, const Value &v)
{
    uint8_t data[16];
    uint8_t blocks = 99;
    return t.find(item, v.record, data, blocks) == AP_Mission_Table::Result::ABSENT && blocks == 0;
}

}

TEST(MissionTable, EmptyWritesNothing)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    EXPECT_EQ(t.entries(), 0U);
    EXPECT_EQ(t.reserved_bytes(), 0U);
    EXPECT_TRUE(absent(t, 3, make_value(1, 1)));
    EXPECT_TRUE(t.remove(3));
    EXPECT_TRUE(t.truncate(0));
    for (uint8_t b : backend.bytes) {
        ASSERT_EQ(b, 0xFF);
    }
    EXPECT_EQ(backend.writes, 0U);
}

TEST(MissionTable, SetFindAcrossReload)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value one = make_value(10, 1);
    const Value two = make_value(20, 2);
    ASSERT_TRUE(t.set(5, one.record, one.data, 1, RECORDS_END));
    ASSERT_TRUE(t.set(3, two.record, two.data, 2, RECORDS_END));
    EXPECT_EQ(t.entries(), 3U);
    EXPECT_EQ(t.reserved_bytes(), 8U + 3U * 12U);

    Table again(backend);
    again.load(RECORDS_END);
    EXPECT_EQ(again.entries(), 3U);
    EXPECT_TRUE(matches(again, 5, one));
    EXPECT_TRUE(matches(again, 3, two));
    EXPECT_TRUE(absent(again, 4, one));
}

TEST(MissionTable, RecordChangeHidesEntry)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    Value v = make_value(7, 2);
    ASSERT_TRUE(t.set(9, v.record, v.data, 2, RECORDS_END));
    ASSERT_TRUE(matches(t, 9, v));
    v.record[14] ^= 1;
    EXPECT_TRUE(absent(t, 9, v));
    // and it comes back only for the same bytes
    v.record[14] ^= 1;
    EXPECT_TRUE(matches(t, 9, v));
}

TEST(MissionTable, DamagedSecondBlockIsNotUsed)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value v = make_value(7, 2);
    ASSERT_TRUE(t.set(9, v.record, v.data, 2, RECORDS_END));
    // slot 1 is the second block; damage its payload
    backend.bytes[SIZE - 8 - 2 * 12 + 4] ^= 0x55;
    uint8_t data[16];
    uint8_t blocks = 0;
    ASSERT_EQ(t.find(9, v.record, data, blocks), AP_Mission_Table::Result::FOUND);
    // callers need both blocks of a two block command: they see only one
    EXPECT_EQ(blocks, 1U);
}

TEST(MissionTable, ReplaceChangesBlockCount)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value a = make_value(1, 1);
    const Value b = make_value(2, 1);
    const Value c = make_value(3, 2);
    ASSERT_TRUE(t.set(2, a.record, a.data, 1, RECORDS_END));
    ASSERT_TRUE(t.set(8, b.record, b.data, 1, RECORDS_END));
    ASSERT_TRUE(t.set(5, c.record, c.data, 2, RECORDS_END));
    EXPECT_EQ(t.entries(), 4U);
    const Value c1 = make_value(4, 1);
    ASSERT_TRUE(t.set(5, c1.record, c1.data, 1, RECORDS_END));
    EXPECT_TRUE(t.has_stale());
    ASSERT_TRUE(t.prune());
    EXPECT_EQ(t.entries(), 3U);
    EXPECT_TRUE(matches(t, 5, c1));
    EXPECT_TRUE(matches(t, 2, a));
    EXPECT_TRUE(matches(t, 8, b));
    ASSERT_TRUE(t.set(5, c.record, c.data, 2, RECORDS_END));
    EXPECT_EQ(t.entries(), 4U);
    EXPECT_TRUE(matches(t, 5, c));
    EXPECT_TRUE(matches(t, 8, b));
    ASSERT_TRUE(t.remove(5));
    EXPECT_TRUE(absent(t, 5, c));
    ASSERT_TRUE(t.prune());
    EXPECT_EQ(t.entries(), 2U);
    EXPECT_TRUE(matches(t, 2, a));
    EXPECT_TRUE(matches(t, 8, b));
    ASSERT_TRUE(t.remove(2));
    ASSERT_TRUE(t.remove(8));
    ASSERT_TRUE(t.prune());
    EXPECT_EQ(t.entries(), 0U);
    // an empty table leaves no trailer behind
    Table again(backend);
    again.load(RECORDS_END);
    EXPECT_EQ(again.entries(), 0U);
}

// Earlier development builds stored an altitude in a tagged entry after the
// parameters. It is not used, but it must not hide or change other entries.
TEST(MissionTable, TaggedAltitudeEntryIsIgnored)
{
    MemBackend backend(SIZE);
    const auto v = make_value(16, 2);
    for (uint8_t n : {0, 1, 2}) {
        // items 1 and 3 have parameters, item 2 also has the tagged entry
        uint16_t slot = 0;
        const auto entry_at = [&backend](uint16_t s) {
            return &backend.bytes[SIZE - 8 - (s + 1U) * 12U];
        };
        AP_Mission_Table::pack_entry(entry_at(slot++), 1, 0, v.record, v.data);
        for (uint8_t block = 0; block < n; block++) {
            AP_Mission_Table::pack_entry(entry_at(slot++), 2, block, v.record, v.data);
        }
        uint8_t check[15 + 12 - 2 + 16];
        uint8_t *tagged = entry_at(slot++);
        const uint16_t item_block = 2 | 0x8000U;
        const uint32_t payload[2] {0x31544C41U, 0xBF900000U};
        memcpy(tagged, &item_block, 2);
        memcpy(tagged + 2, payload, 8);
        memcpy(check, v.record, 15);
        memcpy(check + 15, tagged, 10);
        memcpy(check + 25, v.data, n * 8U);
        const uint16_t crc = ~crc16_ccitt(check, 25 + n * 8U, 0xFFFF);
        memcpy(tagged + 10, &crc, 2);
        AP_Mission_Table::pack_entry(entry_at(slot++), 3, 0, v.record, v.data);
        AP_Mission_Table::pack_trailer(&backend.bytes[SIZE - 8], slot);

        for (uint16_t item : {1, 2, 3}) {
            memcpy(&backend.bytes[4 + item * 15], v.record, 15);
        }
        Table table(backend);
        table.load(RECORDS_END);
        ASSERT_EQ(table.entries(), 3 + n);
        uint8_t data[16] {};
        uint8_t blocks;
        for (uint16_t item : {1, 3}) {
            EXPECT_EQ(table.find(item, v.record, data, blocks), AP_Mission_Table::Result::FOUND);
            EXPECT_EQ(blocks, 1);
        }
        table.find(2, v.record, data, blocks);
        EXPECT_EQ(blocks, n);
        EXPECT_EQ(memcmp(data, v.data, n * 8U), 0);
        // it goes with the others which are not used
        ASSERT_TRUE(table.set(2, v.record, v.data, 1, RECORDS_END));
        ASSERT_TRUE(table.prune());
        EXPECT_EQ(table.entries(), 3U);
        ASSERT_TRUE(table.remove(2));
        ASSERT_TRUE(table.prune());
        EXPECT_EQ(table.entries(), 2U);
        EXPECT_EQ(table.find(3, v.record, data, blocks), AP_Mission_Table::Result::FOUND);
        ASSERT_TRUE(table.erase());
    }
}

TEST(MissionTable, Truncate)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    for (uint16_t item = 1; item <= 6; item++) {
        const Value v = make_value(item, 1 + (item & 1));
        ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
    }
    ASSERT_EQ(t.entries(), 9U);
    ASSERT_TRUE(t.truncate(4));
    // items 1..3 remain: blocks 1+2... item 1 odd=2, 2=1, 3=2
    EXPECT_EQ(t.entries(), 5U);
    EXPECT_TRUE(matches(t, 3, make_value(3, 2)));
    EXPECT_TRUE(absent(t, 4, make_value(4, 1)));
    ASSERT_TRUE(t.truncate(0));
    EXPECT_EQ(t.entries(), 0U);
}

TEST(MissionTable, CapacityLimit)
{
    // room for 20 entries and a few bytes
    constexpr uint32_t END = SIZE - 8 - 20 * 12 - 7;
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(END);
    uint16_t item = 1;
    // fill all the room between the records and the end
    while (t.fits(item, 1, END)) {
        const Value v = make_value(item, 1);
        ASSERT_TRUE(t.set(item, v.record, v.data, 1, END));
        item++;
    }
    EXPECT_EQ(t.entries(), (SIZE - END - 8) / 12);
    EXPECT_LE(END + t.reserved_bytes(), SIZE);
    const Value v = make_value(99, 1);
    EXPECT_FALSE(t.set(item, v.record, v.data, 1, END));
    EXPECT_EQ(t.entries(), item - 1U);
    // a replacement which does not grow the table still fits
    EXPECT_TRUE(t.fits(1, 1, END));
    // a trailer which claims room the records use is ignored
    Table again(backend);
    again.load(END + 15);
    EXPECT_EQ(again.entries(), 0U);
    again.load(END);
    EXPECT_EQ(again.entries(), t.entries());
}

TEST(MissionTable, BadTrailerIsIgnored)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value v = make_value(1, 1);
    ASSERT_TRUE(t.set(4, v.record, v.data, 1, RECORDS_END));
    for (uint32_t i = 0; i < 8; i++) {
        backend.bytes[SIZE - 8 + i] ^= 0x01;
        Table again(backend);
        again.load(RECORDS_END);
        EXPECT_EQ(again.entries(), 0U) << "trailer byte " << i;
        backend.bytes[SIZE - 8 + i] ^= 0x01;
    }
}

TEST(MissionTable, ReadErrorIsReported)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value v = make_value(1, 1);
    ASSERT_TRUE(t.set(4, v.record, v.data, 1, RECORDS_END));
    uint8_t data[16];
    uint8_t blocks;
    backend.arm(1, 0);
    EXPECT_EQ(t.find(4, v.record, data, blocks), AP_Mission_Table::Result::IO_ERROR);
    backend.arm(0, 0);
    EXPECT_EQ(t.find(4, v.record, data, blocks), AP_Mission_Table::Result::FOUND);
}

// Every operation is tried again with each of its writes failing, and with
// each torn. After a reload no value may be wrong, and a failed write
// never costs another item its entry.
TEST(MissionTable, InterruptedChanges)
{
    std::mt19937 rng(7);
    for (int round = 0; round < 40; round++) {
        MemBackend backend(SIZE);
        Table build(backend);
        build.load(RECORDS_END);
        std::map<uint16_t, Value> model;
        const int count = 1 + rng() % 6;
        for (int i = 0; i < count; i++) {
            const uint16_t item = 1 + rng() % 12;
            const Value v = make_value(1 + rng() % 200, 1 + rng() % 2);
            ASSERT_TRUE(build.set(item, v.record, v.data, v.blocks, RECORDS_END));
            model[item] = v;
        }
        const uint16_t item = 1 + rng() % 12;
        const bool removing = rng() % 3 == 0;
        const Value next = make_value(1 + rng() % 200, 1 + rng() % 2);
        const std::vector<uint8_t> before = backend.bytes;

        // how many writes does a clean run take
        auto run = [&](Table &t) {
            return removing ? t.remove(item) : t.set(item, next.record, next.data, next.blocks, RECORDS_END);
        };
        {
            Table clean(backend);
            clean.load(RECORDS_END);
            backend.arm(0, 0);
            ASSERT_TRUE(run(clean));
        }
        const uint32_t total_writes = backend.writes;
        const std::vector<uint8_t> after = backend.bytes;

        for (int mode = 0; mode < 2; mode++) {
            for (uint32_t k = 1; k <= total_writes; k++) {
                backend.bytes = before;
                Table t(backend);
                t.load(RECORDS_END);
                backend.arm(0, mode == 0 ? k : 0, mode == 1 ? k : 0);
                EXPECT_FALSE(run(t)) << "write " << k;
                backend.arm(0, 0);

                Table reloaded(backend);
                reloaded.load(RECORDS_END);
                for (const auto &entry : model) {
                    if (entry.first == item) {
                        const bool old_ok = matches(reloaded, item, entry.second);
                        const bool new_ok = !removing && matches(reloaded, item, next);
                        const bool none = absent(reloaded, item, entry.second);
                        EXPECT_TRUE(old_ok || new_ok || none)
                            << "item " << item << " write " << k << " mode " << mode;
                    } else if (mode == 0) {
                        EXPECT_TRUE(matches(reloaded, entry.first, entry.second))
                            << "item " << entry.first << " lost, changing " << item << ", write " << k;
                    } else {
                        // a torn entry may hide others, but never changes one
                        EXPECT_TRUE(matches(reloaded, entry.first, entry.second) ||
                                    absent(reloaded, entry.first, entry.second))
                            << "item " << entry.first << " wrong, write " << k;
                    }
                }
            }
        }
        backend.bytes = after;
    }
}

TEST(MissionTable, RandomOperationsMatchModel)
{
    std::mt19937 rng(11);
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    std::map<uint16_t, Value> model;
    for (int step = 0; step < 3000; step++) {
        const uint16_t item = 1 + rng() % 25;
        const int op = rng() % 10;
        if (op < 6) {
            const Value v = make_value(1 + rng() % 250, 1 + rng() % 2);
            if (t.fits(item, v.blocks, RECORDS_END)) {
                ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
                model[item] = v;
            } else {
                ASSERT_FALSE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
            }
        } else if (op < 9) {
            ASSERT_TRUE(t.remove(item));
            model.erase(item);
        } else {
            const uint16_t keep = rng() % 26;
            ASSERT_TRUE(t.truncate(keep));
            model.erase(model.lower_bound(keep), model.end());
        }
        if (step % 7 == 0) {
            ASSERT_TRUE(t.prune());
            uint32_t blocks = 0;
            for (const auto &entry : model) {
                blocks += entry.second.blocks;
            }
            ASSERT_EQ(t.entries(), blocks) << "step " << step;
        }
        if (step % 50 == 0) {
            Table again(backend);
            again.load(RECORDS_END);
            ASSERT_EQ(again.entries(), t.entries());
        }
        for (const auto &entry : model) {
            ASSERT_TRUE(matches(t, entry.first, entry.second)) << "step " << step << " item " << entry.first;
        }
    }
}

// Replacing an item does not move the entries of the others
TEST(MissionTable, ReplacingItemsInOrderMovesLittle)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const auto fill = [&]() {
        ASSERT_TRUE(t.erase());
        for (uint16_t item = 1; item <= 24; item++) {
            const Value v = make_value(item, 1 + (item & 1));
            ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
        }
        backend.writes = 0;
    };

    // by items without an entry, with the same records
    fill();
    for (uint16_t item = 1; item <= 24; item++) {
        ASSERT_TRUE(t.remove(item));
        EXPECT_TRUE(absent(t, item, make_value(item, 1 + (item & 1))));
    }
    EXPECT_EQ(backend.writes, 24U);
    ASSERT_TRUE(t.prune());
    EXPECT_EQ(backend.writes, 25U);
    EXPECT_EQ(t.entries(), 0U);

    // by the same items, each one place later
    fill();
    ASSERT_TRUE(t.truncate(24));
    const Value first = make_value(100, 1);
    memcpy(&backend.bytes[4 + 15], first.record, 15);
    ASSERT_TRUE(t.remove(1));
    backend.writes = 0;
    for (uint16_t item = 2; item <= 24; item++) {
        const Value v = make_value(item - 1, 1 + ((item - 1) & 1));
        ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
    }
    EXPECT_LE(backend.writes, 3U * 23U);
    for (uint16_t item = 2; item <= 24; item++) {
        EXPECT_TRUE(matches(t, item, make_value(item - 1, 1 + ((item - 1) & 1))));
    }
}

// A failed or torn write while pruning never gives a wrong value
TEST(MissionTable, InterruptedPrune)
{
    for (bool torn : {false, true}) {
        for (uint32_t k = 1; k < 40; k++) {
            MemBackend backend(SIZE);
            Table t(backend);
            t.load(RECORDS_END);
            for (uint16_t item = 1; item <= 12; item++) {
                const Value v = make_value(item, 1 + (item & 1));
                ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
            }
            for (uint16_t item : {3, 4, 8}) {
                ASSERT_TRUE(t.remove(item));
            }
            backend.arm(0, torn ? 0 : k, torn ? k : 0);
            const bool done = t.prune();
            EXPECT_EQ(done, backend.writes < k);
            backend.arm(0, 0);
            Table again(backend);
            again.load(RECORDS_END);
            // the search needs the entries in order
            uint16_t previous = 0;
            for (uint16_t slot = 0; slot < again.entries() && !torn; slot++) {
                uint16_t item_block;
                memcpy(&item_block, &backend.bytes[SIZE - 8 - (slot + 1U) * 12U], 2);
                const uint16_t key = (item_block << 1) | (item_block >> 15);
                EXPECT_GE(key, previous) << "write " << k << " slot " << slot;
                previous = key;
            }
            for (uint16_t item = 1; item <= 12; item++) {
                const Value v = make_value(item, 1 + (item & 1));
                const bool removed = item == 3 || item == 4 || item == 8;
                uint8_t data[16];
                uint8_t blocks;
                again.find(item, v.record, data, blocks);
                EXPECT_EQ(memcmp(data, v.data, blocks * 8U), 0);
                EXPECT_TRUE(!removed || blocks == 0);
                EXPECT_TRUE(!done || removed || blocks == v.blocks) << "item " << item;
            }
        }
    }
}

// A full table has room for an item which takes over an unused entry
TEST(MissionTable, FullTableReusesAnUnusedEntry)
{
    constexpr uint32_t END = SIZE - 8 - 20 * 12 - 7;
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(END);
    for (uint16_t item = 1; item < 40; item += 2) {
        const Value v = make_value(item, 1);
        ASSERT_TRUE(t.set(item, v.record, v.data, 1, END));
    }
    ASSERT_EQ(t.entries(), 20U);
    EXPECT_FALSE(t.fits(2, 1, END));
    ASSERT_TRUE(t.remove(1));
    EXPECT_TRUE(t.fits(2, 1, END));
    EXPECT_FALSE(t.fits(2, 2, END));
    EXPECT_FALSE(t.fits(4, 1, END));
    const Value v = make_value(200, 1);
    ASSERT_TRUE(t.set(2, v.record, v.data, 1, END));
    EXPECT_EQ(t.entries(), 20U);
    EXPECT_TRUE(matches(t, 2, v));
    for (uint16_t item = 3; item < 40; item += 2) {
        EXPECT_TRUE(matches(t, item, make_value(item, 1))) << item;
    }
}

// Older firmware can store records over the entries and leave the trailer,
// so that a table of anything in any order is loaded after a shorter mission
TEST(MissionTable, OverwrittenEntriesDoNotStopChanges)
{
    std::mt19937 rng(11);
    for (int round = 0; round < 200; round++) {
        MemBackend backend(SIZE);
        Table t(backend);
        t.load(RECORDS_END);
        for (uint16_t item = 1; item <= 20; item++) {
            const Value v = make_value(item, 2);
            ASSERT_TRUE(t.set(item, v.record, v.data, v.blocks, RECORDS_END));
        }
        // some or all of the entries, but not the trailer
        const uint32_t first = SIZE - 8 - 40 * 12;
        const uint32_t end = first + 15 * (1 + rng() % 32);
        for (uint32_t i = first; i < std::min(end, SIZE - 8); i++) {
            backend.bytes[i] = rng();
        }

        Table after(backend);
        after.load(RECORDS_END);
        ASSERT_EQ(after.entries(), 40U);
        for (uint16_t item = 1; item <= 20; item++) {
            const Value v = make_value(100 + item, 1 + (item & 1));
            ASSERT_TRUE(after.set(item, v.record, v.data, v.blocks, RECORDS_END));
        }
        // each new value is found, and is still there after a restart
        Table again(backend);
        again.load(RECORDS_END);
        for (uint16_t item = 1; item <= 20; item++) {
            const Value v = make_value(100 + item, 1 + (item & 1));
            EXPECT_TRUE(matches(after, item, v)) << "round " << round << " item " << item;
            EXPECT_TRUE(matches(again, item, v)) << "round " << round << " item " << item;
        }
        EXPECT_TRUE(after.prune());
        EXPECT_EQ(after.entries(), 30U);
    }
}

// What is left of an older mission can name item 0, which is never stored.
// Its record is read although the entry before it was skipped
TEST(MissionTable, PruneReadsTheRecordOfItemZero)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    for (uint16_t item = 1; item <= 2; item++) {
        const Value v = make_value(item, 1);
        ASSERT_TRUE(t.set(item, v.record, v.data, 1, RECORDS_END));
    }
    const Value v = make_value(7, 1);
    memcpy(&backend.bytes[4], v.record, sizeof(v.record));
    uint8_t *first = &backend.bytes[SIZE - 8 - 12];
    uint8_t *second = first - 12;
    // an item outside the area, then item 0
    AP_Mission_Table::pack_entry(first, 0x7FFF, 0, v.record, v.data);
    AP_Mission_Table::pack_entry(second, 0, 0, v.record, v.data);
    uint8_t expected[12];
    memcpy(expected, second, sizeof(expected));

    Table after(backend);
    after.load(RECORDS_END);
    ASSERT_EQ(after.entries(), 2U);
    ASSERT_TRUE(after.prune());
    EXPECT_EQ(after.entries(), 1U);
    EXPECT_EQ(memcmp(first, expected, sizeof(expected)), 0);
}

// Replace an item's entries with a same-base value while a write fails or
// tears at every position. What a reader then gets is the old value, the
// new value, or a fallback to the base record, never a mixture.
TEST(MissionTable, SameBaseReplacementNeverMixes)
{
    struct Case {
        uint8_t old_blocks, new_blocks;
    };
    const Case cases[] = {
        {2, 2}, {1, 1}, {2, 1}, {1, 2},
    };
    const Value base = make_value(7, 2);
    Value next = base;
    for (uint8_t i = 0; i < 16; i++) {
        next.data[i] ^= 0x5A;
    }
    const Value other = make_value(90, 2);
    for (const Case &c : cases) {
        for (bool torn : {false, true}) {
            for (uint32_t position = 1; position < 40; position++) {
                MemBackend backend(SIZE);
                Table t(backend);
                t.load(RECORDS_END);
                ASSERT_TRUE(t.set(2, other.record, other.data, 2, RECORDS_END));
                ASSERT_TRUE(t.set(4, base.record, base.data, c.old_blocks, RECORDS_END));
                ASSERT_TRUE(t.set(9, other.record, other.data, 2, RECORDS_END));
                backend.arm(0, torn ? 0 : position, torn ? position : 0);
                const bool done = t.set(4, next.record, next.data, c.new_blocks, RECORDS_END);
                backend.arm(0, 0);

                Table again(backend);
                again.load(RECORDS_END);
                uint8_t data[16] {};
                uint8_t blocks = 0;
                again.find(4, base.record, data, blocks);
                const bool old_params = blocks == c.old_blocks && memcmp(data, base.data, blocks * 8U) == 0;
                const bool new_params = blocks == c.new_blocks && memcmp(data, next.data, blocks * 8U) == 0;
                const bool prefix = memcmp(data, base.data, blocks * 8U) == 0 || memcmp(data, next.data, blocks * 8U) == 0;
                // Parameters are one version or fewer blocks of one version.
                const bool ok = old_params || new_params ||
                                (prefix && blocks < std::max(c.old_blocks, c.new_blocks));
                EXPECT_TRUE(ok) << "old " << unsigned(c.old_blocks) << " new " << unsigned(c.new_blocks)
                                << " position " << position << (torn ? " torn" : "") << " blocks " << unsigned(blocks);
                if (done) {
                    EXPECT_TRUE(new_params);
                }
                EXPECT_TRUE(matches(again, 2, other) && matches(again, 9, other)) << "unrelated entry lost";
                // a retry completes the change
                ASSERT_TRUE(again.set(4, next.record, next.data, c.new_blocks, RECORDS_END));
                again.find(4, base.record, data, blocks);
                EXPECT_EQ(blocks, c.new_blocks);
                EXPECT_EQ(memcmp(data, next.data, blocks * 8U), 0);
            }
        }
    }
}

// The pair of blocks in the original report: the first block is written, the
// second fails, so the first is new and the second old.
TEST(MissionTable, SecondBlockFailureIsNotAMixture)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value before = make_value(3, 2);
    Value after = before;
    after.data[0] ^= 0xFF;
    after.data[8] ^= 0xFF;
    ASSERT_TRUE(t.set(1, before.record, before.data, 2, RECORDS_END));
    backend.arm(0, 2);
    EXPECT_FALSE(t.set(1, after.record, after.data, 2, RECORDS_END));
    Table again(backend);
    again.load(RECORDS_END);
    uint8_t data[16] {};
    uint8_t blocks;
    again.find(1, before.record, data, blocks);
    EXPECT_LT(blocks, 2);
}

TEST(MissionTable, EraseDropsEntriesThatWereNeverLoaded)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value one = make_value(1, 2);
    ASSERT_TRUE(t.set(1, one.record, one.data, 2, RECORDS_END));

    // a table that was not loaded does not know the entries are there
    Table fresh(backend);
    fresh.use(backend);
    ASSERT_TRUE(fresh.truncate(0));
    Table kept(backend);
    kept.load(RECORDS_END);
    EXPECT_TRUE(matches(kept, 1, one));

    ASSERT_TRUE(fresh.erase());
    Table after(backend);
    after.load(RECORDS_END);
    EXPECT_EQ(after.entries(), 0U);
    EXPECT_TRUE(absent(after, 1, one));
}

TEST(MissionTable, UnreadableTrailerIsNotEmpty)
{
    MemBackend backend(SIZE);
    Table t(backend);
    t.load(RECORDS_END);
    const Value one = make_value(1, 2);
    const Value two = make_value(2, 1);
    ASSERT_TRUE(t.set(1, one.record, one.data, 2, RECORDS_END));
    const auto saved = backend.bytes;

    // persistent failure: nothing is changed and reads report the error
    backend.fail_all_reads = true;
    Table failed(backend);
    EXPECT_FALSE(failed.load(RECORDS_END));
    EXPECT_TRUE(failed.unreadable());
    uint8_t data[16];
    uint8_t blocks;
    EXPECT_EQ(failed.find(1, one.record, data, blocks), AP_Mission_Table::Result::IO_ERROR);
    backend.writes = 0;
    EXPECT_FALSE(failed.set(2, two.record, two.data, 1, RECORDS_END));
    EXPECT_FALSE(failed.remove(1));
    EXPECT_FALSE(failed.truncate(0));
    EXPECT_FALSE(failed.fits(2, 1, RECORDS_END));
    EXPECT_EQ(backend.writes, 0U);
    EXPECT_EQ(backend.bytes, saved);

    // transient failure: the next change retries the load first
    backend.fail_all_reads = false;
    Table transient(backend);
    backend.arm(1, 0);
    EXPECT_FALSE(transient.load(RECORDS_END));
    ASSERT_TRUE(transient.set(2, two.record, two.data, 1, RECORDS_END));
    EXPECT_FALSE(transient.unreadable());
    Table reboot(backend);
    reboot.load(RECORDS_END);
    EXPECT_EQ(reboot.entries(), 3U);
    EXPECT_EQ(reboot.find(1, one.record, data, blocks), AP_Mission_Table::Result::FOUND);
    EXPECT_EQ(blocks, 2);
    EXPECT_TRUE(matches(reboot, 2, two));
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED

AP_GTEST_MAIN()
