#include <AP_gtest.h>

#include <AP_Math/crc.h>
#include <AP_Mission/AP_Mission_Stage.h>

#include <random>
#include <string>
#include <string.h>
#include <vector>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

namespace {

using Stage = AP_Mission_Stage;
using Table = AP_Mission_Table;

// A staged file in memory which can fail or tear the nth write or sync, and
// which is both the page IO the stage writes and the backend the table reads.
class MemFile : public AP_Mission_PageIO, public AP_Mission_Backend {
public:
    explicit MemFile(uint32_t area) : bytes(Stage::file_size(area), 0xFF), area_size(area) {}
    uint32_t size() const override { return area_size; }
    bool read(uint32_t offset, void *dst, size_t n) const override {
        if (fail_reads || offset + n > bytes.size()) {
            return false;
        }
        memcpy(dst, &bytes[offset], n);
        return true;
    }
    bool read(uint32_t offset, void *dst, uint32_t n) override {
        return static_cast<const MemFile *>(this)->read(offset, dst, size_t(n));
    }
    bool write(uint32_t offset, const void *src, uint32_t n) override {
        op++;
        if (op == fail_at) {
            return false;
        }
        if (offset + n > bytes.size()) {
            return false;
        }
        const uint32_t kept = op == torn_at ? n / 2 : n;
        memcpy(&bytes[offset], src, kept);
        return kept == n;
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        return write(offset, src, uint32_t(n));
    }
    bool sync() override {
        op++;
        return op != fail_at && op != torn_at;
    }
    std::vector<uint8_t> bytes;
    uint32_t area_size;
    uint32_t op = 0;
    uint32_t fail_at = 0;
    uint32_t torn_at = 0;
    bool fail_reads = false;
};

struct Item {
    uint8_t record[15];
    uint8_t params[16];
    uint8_t blocks;
    uint32_t altitude;
};

Item make_item(uint16_t index, uint8_t blocks, uint32_t altitude)
{
    Item item {};
    for (uint8_t i = 0; i < 15; i++) {
        item.record[i] = index * 7 + i;
    }
    for (uint8_t i = 0; i < 16; i++) {
        item.params[i] = (index ^ 0x5A) + i * 3;
    }
    item.blocks = blocks;
    item.altitude = altitude;
    return item;
}

bool stage_all(Stage &stage, const std::vector<Item> &items, uint16_t flags = 0)
{
    if (!stage.begin()) {
        return false;
    }
    for (size_t i = 0; i < items.size(); i++) {
        if (!stage.add(i + 1, items[i].record, items[i].params, items[i].blocks, items[i].altitude)) {
            return false;
        }
    }
    return stage.finish(items.size() + 1, flags);
}

// the finished area built independently, one item at a time
std::vector<uint8_t> reference(uint32_t area, const std::vector<Item> &items)
{
    std::vector<uint8_t> image(area, 0xEE);
    uint32_t slot = 0;
    for (size_t i = 0; i < items.size(); i++) {
        memcpy(&image[4 + 15 * (i + 1)], items[i].record, 15);
        const uint8_t slots = items[i].blocks + (items[i].altitude != 0);
        for (uint8_t b = 0; b < slots; b++, slot++) {
            uint8_t *out = &image[area - 8 - 12 * (slot + 1)];
            if (b == items[i].blocks) {
                Table::pack_altitude(out, i + 1, items[i].record, items[i].params, items[i].blocks, items[i].altitude);
            } else {
                Table::pack_entry(out, i + 1, b, items[i].record, items[i].params);
            }
        }
    }
    if (slot != 0) {
        Table::pack_trailer(&image[area - 8], slot);
    }
    return image;
}

std::vector<Item> sample()
{
    // unequal block counts, chained parameters and a wire altitude
    return {make_item(1, 2, 0x41200000), make_item(2, 0, 0), make_item(3, 1, 0), make_item(4, 0, 0x42C80000), make_item(5, 2, 0)};
}

}

TEST(MissionStage, ImageMatchesFinishedLayoutAndTableReadsIt)
{
    constexpr uint32_t AREA = 1000;
    MemFile file(AREA);
    Stage stage(file, AREA);
    const auto items = sample();
    ASSERT_TRUE(stage_all(stage, items));

    const auto expected = reference(AREA, items);
    const uint32_t records_end = 4 + 15 * (items.size() + 1);
    EXPECT_EQ(0, memcmp(&file.bytes[19], &expected[19], records_end - 19));
    uint16_t entries = 0;
    for (const auto &item : items) {
        entries += item.blocks + (item.altitude != 0);
    }
    const uint32_t reserved = 8 + 12 * entries;
    EXPECT_EQ(0, memcmp(&file.bytes[AREA - reserved], &expected[AREA - reserved], reserved));

    // the table of the finished file finds every entry in the staged one
    Table table(file);
    ASSERT_TRUE(table.load(records_end));
    EXPECT_EQ(entries, table.entries());
    for (size_t i = 0; i < items.size(); i++) {
        uint8_t data[16] {};
        uint8_t blocks = 0;
        uint32_t altitude = 0;
        ASSERT_EQ(Table::Result::FOUND == table.find(i + 1, items[i].record, data, blocks, &altitude), items[i].blocks || items[i].altitude)
            << "item " << i + 1;
        EXPECT_EQ(items[i].blocks, blocks);
        EXPECT_EQ(0, memcmp(data, items[i].params, 8U * blocks));
        EXPECT_EQ(items[i].altitude, altitude);
    }
}

TEST(MissionStage, GoldenHeader)
{
    constexpr uint32_t AREA = 1000;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage_all(stage, sample(), Stage::FLAG_GATE));
    const uint8_t *h = &file.bytes[AREA];
    // magic "STG1", format 1, flags 1, area 1000, count 6, extensions 7
    const uint8_t fixed[] = {0x53, 0x54, 0x47, 0x31, 0x01, 0x00, 0x01, 0x00, 0xE8, 0x03, 0x00, 0x00, 0x06, 0x00, 0x07, 0x00};
    EXPECT_EQ(0, memcmp(h, fixed, sizeof(fixed)));
    for (uint8_t i = 20; i < 30; i++) {
        EXPECT_EQ(0, h[i]);
    }
    uint32_t image_crc;
    memcpy(&image_crc, h + 16, 4);
    // observed value, pinned so a change to the image definition is deliberate
    EXPECT_EQ(0x8C3836C6U, image_crc);
    uint16_t crc16;
    memcpy(&crc16, h + 30, 2);
    EXPECT_EQ(crc16_ccitt(h, 30, 0xFFFF), crc16);
}

TEST(MissionStage, LargeMissionCrossesBuffers)
{
    constexpr uint32_t AREA = 480U * 1024U;
    MemFile file(AREA);
    Stage stage(file, AREA);
    std::vector<Item> items;
    std::mt19937 rng(7);
    for (uint16_t i = 1; i <= 3000; i++) {
        items.push_back(make_item(i, rng() % 3, rng() % 4 == 0 ? 0x40000000 + i : 0));
    }
    ASSERT_TRUE(stage_all(stage, items));
    const auto expected = reference(AREA, items);
    const uint32_t records_end = 4 + 15 * (items.size() + 1);
    EXPECT_EQ(0, memcmp(&file.bytes[19], &expected[19], records_end - 19));
    Stage::Info info;
    ASSERT_EQ(Stage::Status::VALID, Stage::check(file, AREA, info));
    uint32_t reserved = 0;
    memcpy(&reserved, &info.extensions, sizeof(info.extensions));
    EXPECT_EQ(0, memcmp(&file.bytes[AREA - 8 - 12 * info.extensions], &expected[AREA - 8 - 12 * info.extensions], 8 + 12 * info.extensions));
}

TEST(MissionStage, FullAreaWithNoExtensionsKeepsEverySlot)
{
    // 32,767 records including home fill 480 KiB but for 11 bytes
    constexpr uint32_t AREA = 480U * 1024U;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage.begin());
    for (uint16_t i = 1; i < 32767; i++) {
        const Item item = make_item(i, 0, 0);
        ASSERT_TRUE(stage.add(i, item.record, item.params, 0, 0)) << i;
    }
    ASSERT_TRUE(stage.finish(32767, 0));
    // a further item has no room and is refused before anything is written
    EXPECT_FALSE(stage.add(32767, make_item(1, 0, 0).record, make_item(1, 1, 0).params, 1, 0));
    Stage::Info info;
    EXPECT_EQ(Stage::Status::VALID, Stage::check(file, AREA, info));
    EXPECT_EQ(32767, info.count);
    EXPECT_EQ(0, info.extensions);
}

// The last record of a full area cannot carry an extension, and a 32,768th
// is refused, each before anything is written.
TEST(MissionLimits, FullAreaRefusesAnExtensionAndAnotherRecord)
{
    constexpr uint32_t AREA = 480U * 1024U;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage.begin());
    for (uint16_t i = 1; i < 32766; i++) {
        const Item item = make_item(i, 0, 0);
        ASSERT_TRUE(stage.add(i, item.record, item.params, 0, 0));
    }
    const uint32_t writes = file.op;
    const Item with_extension = make_item(32766, 1, 0);
    EXPECT_FALSE(stage.add(32766, with_extension.record, with_extension.params, 1, 0));
    const Item with_altitude = make_item(32766, 0, 0x41200000);
    EXPECT_FALSE(stage.add(32766, with_altitude.record, with_altitude.params, 0, 0x41200000));
    EXPECT_EQ(writes, file.op);
    // refusals leave the stage usable: the plain record still fits
    EXPECT_TRUE(stage.add(32766, with_extension.record, with_extension.params, 0, 0));
    EXPECT_FALSE(stage.add(32767, with_extension.record, with_extension.params, 0, 0));
    EXPECT_FALSE(stage.finish(32768, 0));
    EXPECT_TRUE(stage.finish(32767, 0));
}

// the table's 15-bit item number and 16-bit entry count bound a larger area
TEST(MissionLimits, ItemNumberAndEntryCountBounds)
{
    constexpr uint32_t AREA = 2U * 1024U * 1024U;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage.begin());
    const Item item = make_item(1, 0, 0);
    for (uint32_t i = 1; i <= Table::MAX_ITEM; i++) {
        ASSERT_TRUE(stage.add(i, item.record, item.params, 0, 0)) << i;
    }
    EXPECT_FALSE(stage.add(Table::MAX_ITEM + 1, item.record, item.params, 0, 0));
    // an item which would take the entry count past 16 bits is refused
    MemFile file2(AREA);
    Stage stage2(file2, AREA);
    ASSERT_TRUE(stage2.begin());
    const Item two = make_item(1, 2, 0x41200000);
    uint32_t entries = 0;
    uint16_t i = 1;
    while (entries + 3 <= UINT16_MAX) {
        ASSERT_TRUE(stage2.add(i++, two.record, two.params, 2, 0x41200000));
        entries += 3;
    }
    // 65,535 entries is the most a trailer can count
    EXPECT_FALSE(stage2.add(i, two.record, two.params, 1, 0));
    EXPECT_TRUE(stage2.add(i, two.record, two.params, 0, 0));
}

TEST(MissionLimits, OffsetsAreCheckedBeforeNarrowing)
{
    EXPECT_TRUE(AP_Mission_PageIO::seekable(0, 0));
    EXPECT_TRUE(AP_Mission_PageIO::seekable(480U * 1024U - 512U, 512));
    EXPECT_TRUE(AP_Mission_PageIO::seekable(INT32_MAX, 0));
    EXPECT_TRUE(AP_Mission_PageIO::seekable(INT32_MAX - 4U, 4));
    EXPECT_FALSE(AP_Mission_PageIO::seekable(INT32_MAX - 4U, 5));
    EXPECT_FALSE(AP_Mission_PageIO::seekable(uint64_t(INT32_MAX) + 1U, 0));
    EXPECT_FALSE(AP_Mission_PageIO::seekable(UINT32_MAX, 1));
    EXPECT_FALSE(AP_Mission_PageIO::seekable(uint64_t(4) << 30, 1));
    EXPECT_FALSE(AP_Mission_PageIO::seekable(10, uint64_t(4) << 30));
}

TEST(MissionStage, ExtensionAtTheEdgeFitsOneMoreRecordDoesNot)
{
    constexpr uint32_t AREA = 480U * 1024U;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage.begin());
    for (uint16_t i = 1; i < 32765; i++) {
        const Item item = make_item(i, 0, 0);
        ASSERT_TRUE(stage.add(i, item.record, item.params, 0, 0));
    }
    const Item last = make_item(32765, 1, 0);
    // 32,766 records including home, one 12 byte entry and the trailer
    ASSERT_TRUE(stage.add(32765, last.record, last.params, 1, 0));
    const uint32_t writes = file.op;
    const Item over = make_item(32766, 0, 0);
    EXPECT_FALSE(stage.add(32766, over.record, over.params, 0, 0));
    EXPECT_EQ(writes, file.op);
}

TEST(MissionStage, OutOfSequenceAndOversizeAreRefusedBeforeWriting)
{
    constexpr uint32_t AREA = 200;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage.begin());
    const Item item = make_item(1, 1, 0);
    EXPECT_FALSE(stage.add(2, item.record, item.params, 1, 0));
    EXPECT_TRUE(stage.add(1, item.record, item.params, 1, 0));
    EXPECT_FALSE(stage.add(1, item.record, item.params, 1, 0));
    EXPECT_FALSE(stage.finish(5, 0));
    EXPECT_FALSE(stage.finish(2, 0x8000));
    // 200 bytes: records to 4 + 15 * n, entries and trailer must still fit
    uint16_t n = 2;
    while (stage.add(n, item.record, item.params, 1, 0)) {
        n++;
    }
    EXPECT_LE(4U + 15U * n + 8U + 12U * (n - 1U), AREA);
    EXPECT_GT(4U + 15U * (n + 1U) + 8U + 12U * n, AREA);
}

// every cut in begin, the adds and finish, with a failing or torn write
TEST(MissionStage, NoCutLeavesAValidMixture)
{
    constexpr uint32_t AREA = 1000;
    const auto items = sample();
    const auto old_items = std::vector<Item>{make_item(9, 2, 0x41000000), make_item(8, 1, 0), make_item(7, 0, 0)};

    // count the operations of one full run
    MemFile probe(AREA);
    {
        Stage stage(probe, AREA);
        ASSERT_TRUE(stage_all(stage, items));
    }
    const uint32_t total = probe.op;
    uint32_t valid_new = 0;
    for (const bool torn : {false, true}) {
        for (uint32_t cut = 1; cut <= total; cut++) {
            MemFile file(AREA);
            // a previous valid image is already in the file
            {
                Stage old(file, AREA);
                ASSERT_TRUE(stage_all(old, old_items));
            }
            file.op = 0;
            (torn ? file.torn_at : file.fail_at) = cut;
            Stage stage(file, AREA);
            const bool done = stage_all(stage, items);
            file.fail_at = file.torn_at = 0;
            Stage::Info info;
            const auto status = Stage::check(file, AREA, info);
            if (status == Stage::Status::VALID && info.count != old_items.size() + 1) {
                // only the whole new image, which the writer then said it had
                EXPECT_EQ(items.size() + 1, info.count) << "cut " << cut << " torn " << torn;
                const auto expected = reference(AREA, items);
                EXPECT_EQ(0, memcmp(&file.bytes[19], &expected[19], 15 * items.size())) << "cut " << cut;
                valid_new++;
            } else {
                EXPECT_FALSE(done) << "cut " << cut << " torn " << torn;
            }
            // the earlier image survives only if invalidating it never started
            if (status == Stage::Status::VALID && info.count == old_items.size() + 1) {
                EXPECT_TRUE(cut == 1 && !torn) << "cut " << cut << " torn " << torn;
                EXPECT_FALSE(done);
                continue;
            }
        }
    }
    // cuts after the header write still leave the new image
    EXPECT_GT(valid_new, 0U);
}

TEST(MissionStage, CorruptionAnywhereIsInvalid)
{
    constexpr uint32_t AREA = 1000;
    const auto items = sample();
    uint16_t entries = 0;
    for (const auto &item : items) {
        entries += item.blocks + (item.altitude != 0);
    }
    const uint32_t records_end = 4 + 15 * (items.size() + 1);
    MemFile good(AREA);
    {
        Stage stage(good, AREA);
        ASSERT_TRUE(stage_all(stage, items));
    }
    // each record byte, each entry and trailer byte, and each header byte
    std::vector<uint32_t> positions;
    for (uint32_t p = 19; p < records_end; p++) {
        positions.push_back(p);
    }
    for (uint32_t p = AREA - 8 - 12 * entries; p < AREA + Stage::HEADER_SIZE; p++) {
        positions.push_back(p);
    }
    for (const uint32_t p : positions) {
        MemFile file = good;
        file.bytes[p] ^= 0x10;
        Stage::Info info;
        const auto status = Stage::check(file, AREA, info);
        EXPECT_NE(Stage::Status::VALID, status) << "byte " << p;
    }
    // bytes the image does not cover do not matter
    MemFile file = good;
    file.bytes[records_end + 5] ^= 0xFF;
    file.bytes[4] ^= 0xFF;
    Stage::Info info;
    EXPECT_EQ(Stage::Status::VALID, Stage::check(file, AREA, info));
}

TEST(MissionStage, InvalidatedFileAndForeignHeadersAreNotUsed)
{
    constexpr uint32_t AREA = 1000;
    MemFile file(AREA);
    Stage stage(file, AREA);
    ASSERT_TRUE(stage_all(stage, sample()));
    Stage::Info info;
    // the same file asked about another area size is not that image
    MemFile other = file;
    other.bytes.resize(Stage::file_size(AREA + 16), 0xFF);
    EXPECT_NE(Stage::Status::VALID, Stage::check(other, AREA + 16, info));
    // begin() invalidates it durably
    ASSERT_TRUE(stage.begin());
    EXPECT_EQ(Stage::Status::NONE, Stage::check(file, AREA, info));
    file.fail_reads = true;
    EXPECT_EQ(Stage::Status::IO_ERROR, Stage::check(file, AREA, info));
}

TEST(MissionStage, RandomisedHeadersNeverValidate)
{
    constexpr uint32_t AREA = 1000;
    MemFile good(AREA);
    {
        Stage stage(good, AREA);
        ASSERT_TRUE(stage_all(stage, sample()));
    }
    std::mt19937 rng(3);
    for (int n = 0; n < 2000; n++) {
        MemFile file = good;
        for (uint8_t b = 0; b < 3; b++) {
            file.bytes[AREA + rng() % 32] = rng();
        }
        Stage::Info info;
        if (Stage::check(file, AREA, info) == Stage::Status::VALID) {
            // only if the random bytes left every header byte as it was
            EXPECT_EQ(0, memcmp(&file.bytes[AREA], &good.bytes[AREA], 32));
        }
    }
}

namespace {

// The mission file being replaced, with a shared count of operations which
// can be cut, and the saved mission count.
class Target : public AP_Mission_Backend, public Stage::CountStore {
public:
    explicit Target(uint32_t area) : bytes(area, 0xEE) {}
    uint32_t size() const override { return bytes.size(); }
    bool read(uint32_t offset, void *dst, size_t n) const override {
        memcpy(dst, &bytes[offset], n);
        return true;
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        if (++op == fail_at) {
            return false;
        }
        const size_t kept = op == torn_at ? n / 2 : n;
        memcpy(&bytes[offset], src, kept);
        return kept == n;
    }
    bool flush() override { return ++op != fail_at && op != torn_at; }
    bool save(uint16_t c) override {
        if (++op == fail_at || op == torn_at) {
            return false;
        }
        count = c;
        return true;
    }
    uint32_t version() const { uint32_t v; memcpy(&v, &bytes[0], 4); return v; }
    std::vector<uint8_t> bytes;
    uint16_t count = 0;
    uint32_t op = 0;
    uint32_t fail_at = 0;
    uint32_t torn_at = 0;
};

constexpr uint32_t NORMAL = 0x65AE;
constexpr uint32_t GATE = NORMAL | (1U << 24);
constexpr uint32_t AREA = 1000;

// a mission file holding items, as a committed upload would leave it
void fill(Target &t, const std::vector<Item> &items, uint32_t version = NORMAL)
{
    const auto image = reference(AREA, items);
    memcpy(&t.bytes[4], &image[4], AREA - 4);
    memcpy(&t.bytes[0], &version, 4);
    t.count = items.size() + 1;
}

// everything a mission is made of: records, entries and the trailer
bool holds(const Target &t, const std::vector<Item> &items)
{
    const auto image = reference(AREA, items);
    uint16_t entries = 0;
    for (const auto &item : items) {
        entries += item.blocks + (item.altitude != 0);
    }
    const uint32_t end = 4 + 15 * (items.size() + 1);
    return t.count == items.size() + 1 && memcmp(&t.bytes[19], &image[19], end - 19) == 0 &&
           (entries == 0 || memcmp(&t.bytes[AREA - 8 - 12 * entries], &image[AREA - 8 - 12 * entries], 8 + 12 * entries) == 0);
}

std::vector<Item> old_mission()
{
    return {make_item(21, 1, 0x41000000), make_item(22, 2, 0), make_item(23, 0, 0), make_item(24, 0, 0), make_item(25, 1, 0), make_item(26, 0, 0x42000000), make_item(27, 0, 0)};
}

bool install(MemFile &stage, Target &t, uint32_t gate = GATE)
{
    return Stage::install(stage, t, t, NORMAL, gate);
}

}

TEST(MissionInstall, CopiesTheImageAndClearsTheMarkerLast)
{
    Stage::Info info_unused;
    MemFile stage(AREA);
    Stage writer(stage, AREA);
    const auto items = sample();
    ASSERT_TRUE(stage_all(writer, items));
    Target t(AREA);
    fill(t, old_mission());
    ASSERT_TRUE(install(stage, t));
    EXPECT_EQ(NORMAL, t.version());
    EXPECT_TRUE(holds(t, items));
    Table table(t);
    ASSERT_TRUE(table.load(4 + 15 * (items.size() + 1)));
    uint8_t data[16] {};
    uint8_t blocks = 0;
    EXPECT_EQ(Table::Result::FOUND, table.find(1, items[0].record, data, blocks));
    EXPECT_EQ(2, blocks);
    // the image is used up: installing again does nothing
    EXPECT_EQ(Stage::Status::NONE, Stage::check(stage, AREA, info_unused));
    const auto done_bytes = t.bytes;
    EXPECT_FALSE(install(stage, t));
    EXPECT_EQ(done_bytes, t.bytes);
}

TEST(MissionInstall, ReplacingExtensionsWithNoneClearsTheOldTable)
{
    MemFile stage(AREA);
    Stage writer(stage, AREA);
    std::vector<Item> plain;
    for (uint16_t i = 1; i <= 5; i++) {
        plain.push_back(make_item(i, 0, 0));
    }
    ASSERT_TRUE(stage_all(writer, plain));
    Target t(AREA);
    fill(t, old_mission());
    {
        Table before(t);
        ASSERT_TRUE(before.load(4 + 15 * 8));
        ASSERT_GT(before.entries(), 0);
    }
    ASSERT_TRUE(install(stage, t));
    Table after(t);
    ASSERT_TRUE(after.load(4 + 15 * 6));
    EXPECT_EQ(0, after.entries());
    // the table stays usable and truncation finds nothing stale
    EXPECT_TRUE(after.truncate(3));
    EXPECT_EQ(0, after.entries());
}

// cut every operation of an installation, then recover, as a reboot would
TEST(MissionInstall, EveryCutRecoversAndLegacyNeverSeesAMixture)
{
    const auto items = sample();
    const auto old_items = old_mission();
    // a finished image is used up by installing it, so each run has its own
    const auto fresh = [&](MemFile &stage) {
        Stage writer(stage, AREA);
        return stage_all(writer, items, Stage::FLAG_GATE);
    };

    MemFile probe_stage(AREA);
    ASSERT_TRUE(fresh(probe_stage));
    Target probe(AREA);
    fill(probe, old_items);
    ASSERT_TRUE(install(probe_stage, probe));
    const uint32_t total = probe.op;
    ASSERT_GT(total, 5U);
    uint32_t recovered_pending = 0;
    for (const bool torn : {false, true}) {
        for (uint32_t cut = 1; cut <= total; cut++) {
            MemFile stage(AREA);
            ASSERT_TRUE(fresh(stage));
            Target t(AREA);
            fill(t, old_items);
            (torn ? t.torn_at : t.fail_at) = cut;
            const bool done = install(stage, t);
            t.fail_at = t.torn_at = 0;
            const std::string where = "cut " + std::to_string(cut) + (torn ? " torn" : "");

            // what unmodified firmware would load: only a plain version word
            const uint32_t v = t.version();
            const bool legacy_reads = v == NORMAL || v == GATE;
            if (legacy_reads) {
                EXPECT_TRUE(holds(t, old_items) || holds(t, items)) << where;
            } else {
                EXPECT_FALSE(done) << where;
                EXPECT_NE(0U, v & 0x00FF0000U) << where;
            }
            if (!done && !holds(t, old_items)) {
                recovered_pending++;
            }
            // the reboot: a pending file completes, anything else is left alone
            if ((v & 0x00FF0000U) != 0) {
                ASSERT_TRUE(install(stage, t)) << where;
                recovered_pending++;
            }
            EXPECT_TRUE(holds(t, items) || (cut == 1 && holds(t, old_items))) << where;
            // a gated image ends with the gated version word
            if (holds(t, items)) {
                EXPECT_EQ(GATE, t.version()) << where;
            }
            // a mission which is complete is not changed by recovering again
            if (!holds(t, items)) {
                continue;
            }
            const auto after = t.bytes;
            install(stage, t);
            EXPECT_EQ(after, t.bytes) << where;
        }
    }
    EXPECT_GT(recovered_pending, 0U);
}

TEST(MissionInstall, PendingWithoutAValidImageStaysPendingAndUntouched)
{
    MemFile stage(AREA);
    Stage writer(stage, AREA);
    ASSERT_TRUE(stage_all(writer, sample()));
    Target t(AREA);
    fill(t, old_mission(), NORMAL | (uint32_t(Stage::PENDING_TAG) << 16));
    const auto before = t.bytes;
    const auto count = t.count;
    for (int broken = 0; broken < 4; broken++) {
        MemFile bad = stage;
        switch (broken) {
        case 0: bad.bytes[AREA + 2] ^= 1; break;   // header
        case 1: bad.bytes[30] ^= 1; break;         // image
        case 2: memset(&bad.bytes[AREA], 0, 32); break;  // invalidated
        case 3: bad.fail_reads = true; break;
        }
        EXPECT_FALSE(install(bad, t)) << broken;
        EXPECT_EQ(before, t.bytes) << broken;
        EXPECT_EQ(count, t.count) << broken;
    }
    // an image for another area size is not this file's
    MemFile other(AREA + 8);
    Stage writer2(other, AREA + 8);
    ASSERT_TRUE(stage_all(writer2, sample()));
    EXPECT_FALSE(install(other, t));
    EXPECT_EQ(before, t.bytes);
}

TEST(MissionInstall, MarkerRulesAndGateSupport)
{
    MemFile stage(AREA);
    Stage writer(stage, AREA);
    ASSERT_TRUE(stage_all(writer, sample(), Stage::FLAG_GATE));
    // a build which cannot run a gated mission does not touch the file
    Target t(AREA);
    fill(t, old_mission());
    const auto before = t.bytes;
    EXPECT_FALSE(install(stage, t, 0));
    EXPECT_EQ(before, t.bytes);
    // another marker means another transaction: do not take it over
    for (const uint32_t tag : {1U, 100U, 252U, 254U, 255U}) {
        Target other(AREA);
        fill(other, old_mission(), NORMAL | (tag << 16));
        const auto snapshot = other.bytes;
        EXPECT_FALSE(install(stage, other)) << tag;
        EXPECT_EQ(snapshot, other.bytes) << tag;
    }
    // an unknown version word is not replaced
    Target odd(AREA);
    fill(odd, old_mission(), 0x1234);
    EXPECT_FALSE(install(stage, odd));
    // a valid image installed over a gated file clears the gate when it has none
    MemFile plain_stage(AREA);
    Stage plain(plain_stage, AREA);
    ASSERT_TRUE(stage_all(plain, sample()));
    Target gated(AREA);
    fill(gated, old_mission(), GATE);
    ASSERT_TRUE(install(plain_stage, gated));
    EXPECT_EQ(NORMAL, gated.version());
}

// run the whole upload completion as the IO thread would: finish the image,
// verify it and install it, a step at a time
namespace {

struct Run {
    bool done;
    bool counted;
    uint32_t max_ops;
};

Run run_steps(MemFile &stage, Stage &writer, Target &t)
{
    Stage::Install job(stage, t, NORMAL, GATE, &writer);
    Run run {false, false, 0};
    for (;;) {
        const uint32_t before = stage.op + t.op;
        const auto status = job.step();
        run.max_ops = std::max(run.max_ops, stage.op + t.op - before);
        if (status == Stage::Install::Status::DONE) {
            run.done = true;
            return run;
        }
        if (status == Stage::Install::Status::FAILED) {
            return run;
        }
        if (status == Stage::Install::Status::NEED_COUNT) {
            run.counted = true;
            job.count_saved(t.save(job.count()));
        }
    }
}

}

TEST(MissionInstall, StepsAreBoundedAndFinishTheImageThemselves)
{
    MemFile stage(AREA);
    Stage writer(stage, AREA);
    const auto items = sample();
    ASSERT_TRUE(writer.begin());
    for (size_t i = 0; i < items.size(); i++) {
        ASSERT_TRUE(writer.add(i + 1, items[i].record, items[i].params, items[i].blocks, items[i].altitude));
    }
    Target t(AREA);
    fill(t, old_mission());
    // the writer's remaining steps are part of the job
    ASSERT_TRUE(writer.finish_begin(items.size() + 1, 0));
    const auto run = run_steps(stage, writer, t);
    EXPECT_TRUE(run.done);
    EXPECT_TRUE(run.counted);
    EXPECT_TRUE(holds(t, items));
    EXPECT_EQ(NORMAL, t.version());
    // no step does more than one read, one write and one sync or flush
    EXPECT_LE(run.max_ops, 3U);
}

TEST(MissionInstall, StepwiseCutsNeverMixAndRecover)
{
    const auto items = sample();
    const auto old_items = old_mission();
    MemFile probe(AREA);
    Stage pw(probe, AREA);
    ASSERT_TRUE(pw.begin());
    for (size_t i = 0; i < items.size(); i++) {
        ASSERT_TRUE(pw.add(i + 1, items[i].record, items[i].params, items[i].blocks, items[i].altitude));
    }
    Target pt(AREA);
    fill(pt, old_items);
    ASSERT_TRUE(pw.finish_begin(items.size() + 1, Stage::FLAG_GATE));
    ASSERT_TRUE(run_steps(probe, pw, pt).done);
    ASSERT_TRUE(holds(pt, items));
    const uint32_t stage_ops = probe.op;
    const uint32_t target_ops = pt.op;
    // cut a stage operation, then a target operation
    for (const bool in_target : {false, true}) {
        for (const bool torn : {false, true}) {
            const uint32_t total = in_target ? target_ops : stage_ops;
            for (uint32_t cut = 1; cut <= total; cut++) {
                MemFile stage(AREA);
                Stage writer(stage, AREA);
                ASSERT_TRUE(writer.begin());
                for (size_t i = 0; i < items.size(); i++) {
                    ASSERT_TRUE(writer.add(i + 1, items[i].record, items[i].params, items[i].blocks, items[i].altitude));
                }
                ASSERT_TRUE(writer.finish_begin(items.size() + 1, Stage::FLAG_GATE));
                // the operations of begin() and the adds are not part of the run
                stage.op = 0;
                Target t(AREA);
                fill(t, old_items);
                if (in_target) {
                    (torn ? t.torn_at : t.fail_at) = cut;
                } else {
                    (torn ? stage.torn_at : stage.fail_at) = cut;
                }
                const auto run = run_steps(stage, writer, t);
                stage.fail_at = stage.torn_at = 0;
                t.fail_at = t.torn_at = 0;
                const std::string where = std::string(in_target ? "target" : "stage") + " cut " + std::to_string(cut) + (torn ? " torn" : "");
                const uint32_t v = t.version();
                if (v == NORMAL || v == GATE) {
                    EXPECT_TRUE(holds(t, old_items) || holds(t, items)) << where;
                }
                if (!run.done) {
                    // a reboot: a pending file completes from a valid image, an
                    // unfinished image is never used and the file is not pending
                    if ((v & 0x00FF0000U) != 0) {
                        ASSERT_TRUE(install(stage, t)) << where;
                        EXPECT_TRUE(holds(t, items)) << where;
                    } else {
                        EXPECT_TRUE(holds(t, old_items) || holds(t, items)) << where;
                    }
                }
            }
        }
    }
}

AP_GTEST_MAIN()
