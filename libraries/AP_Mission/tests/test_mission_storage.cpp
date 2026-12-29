#include <AP_gtest.h>
#include <atomic>
#include <chrono>
#include <thread>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Mission/AP_Mission.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if AP_MISSION_ENABLED
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};

class DummyMissionHolder {
public:
    bool start_command(const AP_Mission::Mission_Command& cmd) { return false; }
    bool verify_command(const AP_Mission::Mission_Command& cmd) { return false; }
    void exit_mission() {}
    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::verify_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::exit_mission, void)};
};
static DummyMissionHolder mission_holder;

using Record = AP_Mission_Storage::Record;
using Extension = AP_Mission_Storage::Extension;

// Flags, signed 24-bit altitude, then both coordinates. In particular
// the final two bytes of longitude must survive the 16-bit ID.
static constexpr uint8_t location[12] {
    0xC5, 0x11, 0x22, 0xFF, 0x19, 0x2A, 0x33, 0xEA, 0x14, 0x25, 0x36, 0x57
};

TEST(MissionStorage, LocationWithWideID)
{
    Record record {};
    uint8_t result[12] {};
    uint16_t param = 123;
    record.pack_location16(MAV_CMD_USER_1, 0, location);
    EXPECT_EQ(record.id(), MAV_CMD_USER_1);
    ASSERT_TRUE(record.unpack_location16(param, result, nullptr));
    EXPECT_EQ(param, 0);
    EXPECT_EQ(memcmp(location, result, sizeof(location)), 0);

    record.pack_location16(MAV_CMD_USER_1, UINT16_MAX, location);
    EXPECT_FALSE(record.unpack_location16(param, result, nullptr));
    const Extension invalid {1.5f, 0, 0, 0};
    EXPECT_FALSE(record.unpack_location16(param, result, &invalid));
    const Extension extra {UINT16_MAX, 0, 0, 0};
    ASSERT_TRUE(record.unpack_location16(param, result, &extra));
    EXPECT_EQ(param, UINT16_MAX);
    EXPECT_EQ(memcmp(location, result, sizeof(location)), 0);
}

TEST(MissionStorage, LegacyRecords)
{
    Record record {};
    record.pack(MAV_CMD_NAV_WAYPOINT, 0xABCD, location);
    EXPECT_EQ(record.id(), MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(record.p1(), 0xABCD);
    EXPECT_EQ(memcmp(record.bytes + 3, location, 12), 0);
    record.pack(MAV_CMD_NAV_SCRIPT_TIME, 0xDCBA, location);
    EXPECT_EQ(record.id(), MAV_CMD_NAV_SCRIPT_TIME);
    EXPECT_EQ(record.p1(), 0xDCBA);
    EXPECT_EQ(memcmp(record.bytes + 5, location, 10), 0);
}

// with or without extensions, no table is left for another build to find
TEST(MissionStorage, ClearingAnUnknownFormatClearsItsTable)
{
    StorageAccess area {StorageManager::StorageMission};
    AP_Mission_Storage storage {};
    const char marker[] {'M', 'T', 'B', '1'};
    const uint16_t offset = area.size() - 8U;
    ASSERT_TRUE(storage.set_version(0x1234));
    ASSERT_TRUE(area.write_block(offset, marker, sizeof(marker)));
    AP_Mission &mission = mission_holder.mission;
    mission.init();
    char found[sizeof(marker)];
    // it is left alone until it is cleared
    ASSERT_TRUE(area.read_block(found, offset, sizeof(found)));
    EXPECT_EQ(memcmp(found, marker, sizeof(found)), 0);
    ASSERT_TRUE(mission.clear());
    ASSERT_TRUE(area.read_block(found, offset, sizeof(found)));
    EXPECT_NE(memcmp(found, marker, sizeof(found)), 0);
    uint32_t version = 0;
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, uint32_t(AP_MISSION_EEPROM_VERSION));
}

#if AP_MISSION_INDEX_ENABLED
// the index changes on other threads, so nothing reads it without the semaphore
TEST(MissionStorage, IndexIsReadUnderTheSemaphore)
{
    const AP_Mission &mission = mission_holder.mission;
    std::atomic<bool> pending_done {false};
    std::atomic<bool> failure_done {false};
    std::thread pending;
    std::thread failure;
    {
        WITH_SEMAPHORE(mission_holder.mission.get_semaphore());
        pending = std::thread([&]() { mission.index_pending(); pending_done = true; });
        failure = std::thread([&]() { uint16_t item; mission.index_failure(item); failure_done = true; });
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        EXPECT_FALSE(pending_done);
        EXPECT_FALSE(failure_done);
    }
    pending.join();
    failure.join();
    EXPECT_TRUE(pending_done);
    EXPECT_TRUE(failure_done);
}

// the main loop does not wait for an upload which holds the semaphore
TEST(MissionStorage, IndexUpdateDoesNotWait)
{
    std::atomic<bool> done {false};
    std::thread update;
    {
        WITH_SEMAPHORE(mission_holder.mission.get_semaphore());
        update = std::thread([&]() { mission_holder.mission.index_update(1000); done = true; });
        for (uint16_t i = 0; i < 2000 && !done; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        EXPECT_TRUE(done);
    }
    update.join();
    // and it gives the semaphore back
    mission_holder.mission.index_update(1000);
    std::thread other([&]() {
        EXPECT_TRUE(mission_holder.mission.get_semaphore().take(1000));
        mission_holder.mission.get_semaphore().give();
    });
    other.join();
}
#endif // AP_MISSION_INDEX_ENABLED

#if AP_MISSION_EXTENSIONS_ENABLED
// A legacy reader clears a mission whose version word it does not know and
// skips a record it does not know, so the version must change first.
static Record wide_record()
{
    Record record {};
    record.pack_location16(MAV_CMD_CONDITION_GATE, 0, location);
    return record;
}

static bool same_record(AP_Mission_Storage &storage, uint32_t index, const Record &expected)
{
    Record actual {};
    return storage.read(index, actual) && memcmp(actual.bytes, expected.bytes, sizeof(actual.bytes)) == 0;
}

// set by store() when exact values were not kept
static bool inexact;

TEST(MissionStorage, WideMarkerPrecedesRecord)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    const Record wide = wide_record();
    ASSERT_TRUE(storage.store(1, wide, 1, nullptr, inexact, true));
    EXPECT_TRUE(same_record(storage, 1, wide));
    uint32_t version = 0;
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, uint32_t(AP_Mission_Storage::WIDE_VERSION));
    // the check made by legacy firmware
    EXPECT_NE(version, uint32_t(AP_MISSION_EEPROM_VERSION));
    EXPECT_FALSE(AP_Mission_Storage::committed(version, false));
    EXPECT_TRUE(AP_Mission_Storage::committed(version, true));
}

TEST(MissionStorage, NoMarkerWhenTheExtensionDoesNotFit)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    const Extension extension {1, 0, 0, 0};
    const uint16_t full = storage.capacity();
    EXPECT_FALSE(storage.store(full, wide_record(), full, &extension, inexact, true));
    EXPECT_FALSE(storage.wide_marked());
}

static Record waypoint_record(uint16_t p1)
{
    Record record {};
    record.pack(MAV_CMD_NAV_WAYPOINT, p1, location);
    return record;
}

static bool has_extension(const AP_Mission_Storage &storage, uint16_t index, uint16_t p1)
{
    Extension extension;
    bool found = false;
    EXPECT_TRUE(storage.read_extension(index, waypoint_record(p1), extension, found));
    return found;
}

TEST(MissionStorage, SpaceOfLaterItemsIsOnlyTakenWhenTheyAreReplaced)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    const Extension extension {1.5f, 2, 3, 4};
    // fill the table from the last item backwards, until nothing more fits
    const uint16_t count = storage.capacity() / 2;
    for (uint16_t i = 1; i < count; i++) {
        ASSERT_TRUE(storage.store(i, waypoint_record(7), count, nullptr, inexact));
    }
    uint16_t first = count - 1U;
    inexact = false;
    while (first > 1) {
        ASSERT_TRUE(storage.store(first, waypoint_record(7), count, &extension, inexact));
        if (inexact) {
            break;
        }
        first--;
    }
    ASSERT_GT(first, 1);
    ASSERT_TRUE(has_extension(storage, first + 1U, 7));
    ASSERT_TRUE(has_extension(storage, count - 1U, 7));

    // a single item does not take the space of the others
    EXPECT_FALSE(has_extension(storage, first, 7));
    inexact = false;
    EXPECT_TRUE(storage.store(1, waypoint_record(7), count, &extension, inexact));
    EXPECT_TRUE(inexact);
    EXPECT_FALSE(has_extension(storage, 1, 7));
    EXPECT_TRUE(has_extension(storage, first + 1U, 7));
    EXPECT_TRUE(has_extension(storage, count - 1U, 7));

    // an item which needs no space leaves them alone
    EXPECT_TRUE(storage.store(1, waypoint_record(7), count, nullptr, inexact, false, true));
    EXPECT_TRUE(has_extension(storage, first + 1U, 7));
    EXPECT_TRUE(has_extension(storage, count - 1U, 7));

    // an item of a whole new mission can take it
    inexact = false;
    EXPECT_TRUE(storage.store(1, waypoint_record(7), count, &extension, inexact, false, true));
    EXPECT_FALSE(inexact);
    EXPECT_TRUE(has_extension(storage, 1, 7));
    EXPECT_FALSE(has_extension(storage, count - 1U, 7));
    ASSERT_TRUE(storage.erase_extensions());
}

// a record beyond the end of the mission could overwrite the table
TEST(MissionStorage, NoItemPastTheEnd)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    const Extension extension {1.5f, 2, 3, 4};
    ASSERT_TRUE(storage.store(1, waypoint_record(7), 1, &extension, inexact));
    ASSERT_TRUE(storage.store(2, waypoint_record(7), 2, &extension, inexact));
    EXPECT_FALSE(storage.store(4, waypoint_record(7), 3, nullptr, inexact));
    EXPECT_FALSE(storage.store(storage.capacity() - 1U, waypoint_record(7), 3, nullptr, inexact));
    EXPECT_TRUE(has_extension(storage, 1, 7));
    EXPECT_TRUE(has_extension(storage, 2, 7));
    EXPECT_TRUE(storage.store(3, waypoint_record(7), 3, nullptr, inexact));
    ASSERT_TRUE(storage.erase_extensions());
}

TEST(MissionStorage, RecordsTakeTheSpaceOfExtensions)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    const Extension extension {1.5f, 2, 3, 4};
    const uint16_t full = storage.capacity();
    uint16_t exact = 0;
    inexact = false;
    for (uint16_t i = 1; i < full; i++) {
        ASSERT_TRUE(storage.store(i, waypoint_record(7), i, &extension, inexact)) << i;
        ASSERT_TRUE(same_record(storage, i, waypoint_record(7))) << i;
        if (i == full / 3) {
            // everything still fits
            EXPECT_FALSE(inexact);
            EXPECT_TRUE(has_extension(storage, i, 7));
        }
        if (i == full * 2 / 3) {
            // the first items keep their values, without a gap
            EXPECT_TRUE(inexact);
            while (has_extension(storage, exact + 1U, 7)) {
                exact++;
            }
            EXPECT_GT(exact, 10);
            for (uint16_t j = exact + 1U; j <= i; j++) {
                ASSERT_FALSE(has_extension(storage, j, 7)) << j;
            }
        }
    }
    // no item has an extension now, and all have their records
    for (uint16_t i = 1; i < full; i++) {
        ASSERT_TRUE(same_record(storage, i, waypoint_record(7))) << i;
        ASSERT_FALSE(has_extension(storage, i, 7)) << i;
    }
    ASSERT_TRUE(storage.erase_extensions());
}

TEST(MissionStorage, NoStaleExtensionWhenANewOneDoesNotFit)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    // one block for item 1, then no room for a second
    Record land {};
    land.pack(MAV_CMD_NAV_LAND, 12, location);
    const Extension one {12.5f, 0, 0, 0};
    const Extension two {12.5f, 1, 3, 4};
    const uint16_t count = storage.capacity() - 1U;
    ASSERT_TRUE(storage.store(1, land, count, &one, inexact));
    Extension read;
    bool found = false;
    ASSERT_TRUE(storage.read_extension(1, land, read, found));
    ASSERT_TRUE(found);
    inexact = false;
    ASSERT_TRUE(storage.store(1, land, count, &two, inexact));
    EXPECT_TRUE(inexact);
    ASSERT_TRUE(storage.read_extension(1, land, read, found));
    EXPECT_FALSE(found);
    ASSERT_TRUE(storage.erase_extensions());
}

// an extension without which its record cannot be read is never dropped
TEST(MissionStorage, RequiredExtensionIsKept)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    Record wide {};
    wide.pack_location16(MAV_CMD_CONDITION_GATE, 9, location);
    ASSERT_TRUE(wide.needs_extension());
    ASSERT_FALSE(wide_record().needs_extension());
    ASSERT_FALSE(waypoint_record(0xFFFF).needs_extension());
    const Extension p1 {9, 0, 0, 0};
    ASSERT_TRUE(storage.store(1, wide, 1, &p1, inexact, true));
    const uint16_t full = storage.capacity();
    uint16_t i = 2;
    while (i < full && storage.store(i, waypoint_record(7), i, nullptr, inexact)) {
        i++;
    }
    EXPECT_LT(i, full);
    EXPECT_GE(i, full - 3U);
    Extension read;
    bool found = false;
    ASSERT_TRUE(storage.read_extension(1, wide, read, found));
    EXPECT_TRUE(found);
    ASSERT_TRUE(storage.erase_extensions());
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
}

TEST(MissionStorage, SameRecordWithoutItsExtension)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    ASSERT_TRUE(storage.erase_extensions());
    const Extension extension {1.5f, 2, 3, 4};
    ASSERT_TRUE(storage.store(1, waypoint_record(7), 1, &extension, inexact));
    ASSERT_TRUE(has_extension(storage, 1, 7));
    ASSERT_TRUE(storage.store(1, waypoint_record(7), 2, nullptr, inexact, false, true));
    EXPECT_FALSE(has_extension(storage, 1, 7));
}

TEST(MissionStorage, NoWideRecordWithoutMarker)
{
    AP_Mission_Storage storage {};
    // a version this firmware does not recognise cannot be marked
    ASSERT_TRUE(storage.set_version(0x1234));
    Record before {};
    before.pack(MAV_CMD_NAV_WAYPOINT, 7, location);
    ASSERT_TRUE(storage.write(1, before));
    EXPECT_FALSE(storage.store(1, wide_record(), 1, nullptr, inexact, true));
    EXPECT_FALSE(storage.write(1, wide_record(), true));
    EXPECT_TRUE(same_record(storage, 1, before));
    uint32_t version = 0;
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, 0x1234U);
}

TEST(MissionStorage, OrdinaryRecordKeepsLegacyVersion)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    Record record {};
    record.pack(MAV_CMD_NAV_WAYPOINT, 7, location);
    ASSERT_TRUE(storage.store(1, record, 1, nullptr, inexact));
    EXPECT_FALSE(storage.wide_marked());
    uint32_t version = 0;
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, uint32_t(AP_MISSION_EEPROM_VERSION));
}

TEST(MissionStorage, WideMarkerCleared)
{
    AP_Mission_Storage storage {};
    ASSERT_TRUE(storage.set_version(AP_MISSION_EEPROM_VERSION));
    EXPECT_TRUE(storage.unmark_wide());
    ASSERT_TRUE(storage.mark_wide());
    EXPECT_TRUE(storage.wide_marked());
    ASSERT_TRUE(storage.unmark_wide());
    EXPECT_FALSE(storage.wide_marked());
    uint32_t version = 0;
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, uint32_t(AP_MISSION_EEPROM_VERSION));
    // a version which is neither value is left alone
    ASSERT_TRUE(storage.set_version(0x1234));
    EXPECT_FALSE(storage.unmark_wide());
    EXPECT_FALSE(storage.mark_wide());
    ASSERT_TRUE(storage.read_version(version));
    EXPECT_EQ(version, 0x1234U);
}
#endif // AP_MISSION_EXTENSIONS_ENABLED

#if AP_MISSION_EXTENSIONS_ENABLED
TEST(MissionStorage, WaypointParameters)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    item.seq = 1;
    item.param4 = NAN;
    AP_Mission::Mission_Command cmd {};
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    mavlink_mission_item_int_t result {};
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_TRUE(isnan(result.param4));

    item.param1 = 0.75f;
    item.param2 = 500.25f;
    item.param3 = 300.5f;
    item.param4 = -12.5f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_TRUE(cmd.extension.valid(item.command));
    EXPECT_EQ(cmd.get_loiter_time_ms(), 750U);
    EXPECT_FLOAT_EQ(cmd.waypoint_acceptance_m(), item.param2);
    EXPECT_FLOAT_EQ(cmd.waypoint_passby_m(), item.param3);
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.param1, item.param1);
    EXPECT_FLOAT_EQ(result.param2, item.param2);
    EXPECT_FLOAT_EQ(result.param3, item.param3);
    EXPECT_FLOAT_EQ(result.param4, item.param4);
}

// values which an extension cannot hold are stored as they are without one
TEST(MissionStorage, OutOfRangeValuesUseTheRecord)
{
    const struct {
        uint16_t id;
        float p1, p2, p3, p4;
        int32_t x;
        uint16_t record_p1;
    } cases[] {
        {MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 70000, 0, 0, 4464},
        {MAV_CMD_NAV_LOITER_TO_ALT, 0, -70000, 0, 0, 0, 4464},
        {MAV_CMD_NAV_LOITER_TURNS, 300, 0, 50, 0, 0, 255 | 50 << 8},
        {MAV_CMD_NAV_LOITER_TIME, 70000, 0, 50, 0, 0, 4464},
        {MAV_CMD_NAV_TAKEOFF, 70000, 0, 0, 0, 0, 4464},
        {MAV_CMD_NAV_LAND, 70000, 0, 0, 0, 0, 4464},
        {MAV_CMD_DO_GUIDED_LIMITS, 65536, 0, 0, 0, 0, 0},
        {MAV_CMD_DO_SET_RESUME_REPEAT_DIST, 70000, 0, 0, 0, 0, 4464},
        {MAV_CMD_NAV_ALTITUDE_WAIT, 100, 1, 256, 0, 0, 0},
        {MAV_CMD_DO_ENGINE_CONTROL, 1, 0, 656, 0, 0, 0},
#if AP_EXTERNAL_BINDING_ENABLED
        {MAV_CMD_NAV_SCRIPT_TIME, 4, 256, 0, 0, 0, 0},
        {MAV_CMD_NAV_SCRIPT_TIME, 4.5f, 10, 0, 0, 0, 0},
        {MAV_CMD_NAV_SCRIPT_TIME, 4, 10, 0, 0, 40000, 0},
#endif // AP_EXTERNAL_BINDING_ENABLED
        {MAV_CMD_NAV_ATTITUDE_TIME, 10, 181, 0, 0, 0, 0},
        {MAV_CMD_NAV_ATTITUDE_TIME, 10, 0, 91, 0, 0, 0},
        {MAV_CMD_NAV_ATTITUDE_TIME, 10, 0, 0, 361, 0, 0},
        {MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 10, 20, 0, 0, 256, 0},
    };
    for (const auto &c : cases) {
        SCOPED_TRACE(c.id);
        mavlink_mission_item_int_t item {};
        item.command = c.id;
        item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        item.param1 = c.p1;
        item.param2 = c.p2;
        item.param3 = c.p3;
        item.param4 = c.p4;
        item.x = c.x;
        AP_Mission::Mission_Command cmd {};
        ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
        EXPECT_EQ(cmd.p1, c.record_p1);
        EXPECT_FALSE(cmd.has_extension);
        EXPECT_TRUE(cmd.inexact);
    }
}

static AP_Mission::Mission_Command command_from(uint16_t id, float p1, float p2, float p3, float p4)
{
    mavlink_mission_item_int_t item {};
    item.command = id;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    item.param1 = p1;
    item.param2 = p2;
    item.param3 = p3;
    item.param4 = p4;
    if (AP_Mission::cmd_has_location(id)) {
        item.x = -353629381;
        item.y = 1491650857;
        item.z = 10;
    }
    AP_Mission::Mission_Command cmd {};
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    return cmd;
}

// a yaw which is only kept for download must not restart the current waypoint
TEST(MissionStorage, DownloadOnlyYawDoesNotMakeADifferentCommand)
{
    const struct {
        uint16_t id;
        float p1;
        float other_p1;
        float p2;
        float p3;
    } cases[] {
        {MAV_CMD_NAV_WAYPOINT, 5, 6, 0, 0},
        {MAV_CMD_NAV_WAYPOINT, 5.5f, 5.75f, 12, 0},
        {MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 0, 60},
        {MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 0, 60.5f},
        {MAV_CMD_NAV_TAKEOFF, 12, 13, 0, 0},
        {MAV_CMD_NAV_TAKEOFF, 12.5f, 13, 0, 0},
        {MAV_CMD_NAV_LAND, 14, 15, 0, 0},
        {MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 0, 0},
        {MAV_CMD_NAV_VTOL_LAND, 0, 0, 0, 25},
    };
    for (const auto &c : cases) {
        SCOPED_TRACE(c.id);
        const auto north = command_from(c.id, c.p1, c.p2, c.p3, 0);
        const auto east = command_from(c.id, c.p1, c.p2, c.p3, 90);
        const auto other = command_from(c.id, c.p1, c.p2, c.p3, 45.5f);
        const auto unset = command_from(c.id, c.p1, c.p2, c.p3, NAN);
        EXPECT_TRUE(north == east);
        EXPECT_TRUE(east == other);
        EXPECT_TRUE(east == unset);
        EXPECT_TRUE(north == unset);
        if (c.p1 < c.other_p1) {
            EXPECT_TRUE(east != command_from(c.id, c.other_p1, c.p2, c.p3, 90));
            EXPECT_TRUE(north != command_from(c.id, c.other_p1, c.p2, c.p3, 90));
        }
    }
    // the radius beside a yaw
    EXPECT_TRUE(command_from(MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 60, 90) !=
                command_from(MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 60.5f, 90));
}

// nor may the acceptance and pass-by distances of a waypoint. Only Plane flies
// them, and this test is not built for Plane
TEST(MissionStorage, WaypointDistancesDoNotMakeADifferentCommand)
{
    const auto cmd = command_from(MAV_CMD_NAV_WAYPOINT, 5.5f, 12.25f, 7.75f, 90);
    const auto other = command_from(MAV_CMD_NAV_WAYPOINT, 5.5f, 10.25f, 8.75f, 90);
    const auto none = command_from(MAV_CMD_NAV_WAYPOINT, 5, 0, 0, 0);
    EXPECT_TRUE(cmd == other);
    EXPECT_TRUE(none == command_from(MAV_CMD_NAV_WAYPOINT, 5, 12.25f, 7.75f, 0));
    EXPECT_TRUE(cmd != none);
}

// a param4 which a vehicle flies
TEST(MissionStorage, FlownParam4MakesADifferentCommand)
{
    // the yaw of an attitude and the argument of a script
    EXPECT_TRUE(command_from(MAV_CMD_NAV_ATTITUDE_TIME, 5, 0, 0, 10.25f) !=
                command_from(MAV_CMD_NAV_ATTITUDE_TIME, 5, 0, 0, 10.5f));
#if AP_EXTERNAL_BINDING_ENABLED
    EXPECT_TRUE(command_from(MAV_CMD_NAV_SCRIPT_TIME, 5, 10, 0, 1.25f) !=
                command_from(MAV_CMD_NAV_SCRIPT_TIME, 5, 10, 0, 1.25001f));
#endif // AP_EXTERNAL_BINDING_ENABLED
    // where to leave a loiter
    EXPECT_TRUE(command_from(MAV_CMD_NAV_LOITER_TURNS, 2, 0, 60, 0) !=
                command_from(MAV_CMD_NAV_LOITER_TURNS, 2, 0, 60, 1));
    EXPECT_TRUE(command_from(MAV_CMD_NAV_LOITER_TIME, 20, 0, 60, 0) !=
                command_from(MAV_CMD_NAV_LOITER_TIME, 20, 0, 60, 1));
    EXPECT_TRUE(command_from(MAV_CMD_NAV_LOITER_TO_ALT, 0, 60, 0, 0) !=
                command_from(MAV_CMD_NAV_LOITER_TO_ALT, 0, 60, 0, 1));
    // the direction Plane turns in a deep stall landing
    EXPECT_TRUE(command_from(MAV_CMD_NAV_LAND, 0, 0, 0, 90) !=
                command_from(MAV_CMD_NAV_LAND, 0, 0, 0, -90));
}

// the bytes between the fields hold whatever was in memory before
TEST(MissionStorage, PaddingDoesNotMakeADifferentCommand)
{
    using Command = AP_Mission::Mission_Command;
    Command a;
    Command b;
    memset((void *)&a, 0x00, sizeof(a));
    memset((void *)&b, 0xFF, sizeof(b));
    for (Command *each : {&a, &b}) {
        Command &cmd = *each;
        cmd.index = 3;
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        cmd.p1 = 5;
        cmd.type_specific_bits = 0;
        cmd.has_extension = false;
        cmd.extension = {};
        Location &loc = cmd.content.location;
        loc.relative_alt = 1;
        loc.loiter_ccw = 0;
        loc.terrain_alt = 0;
        loc.origin_alt = 0;
        loc.loiter_xtrack = 0;
        loc.alt = 1000;
        loc.lat = -353629381;
        loc.lng = 1491650857;
    }
    ASSERT_NE(memcmp((const void *)&a, (const void *)&b, sizeof(Command)), 0);
    EXPECT_TRUE(a == b);
    b.content.location.loiter_ccw = 1;
    EXPECT_TRUE(a != b);
}

TEST(MissionStorage, AltitudeIsTheNearestCentimetre)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.x = -353629381;
    item.y = 1491650857;
    const struct { float z; int32_t cm; } cases[] = {
        // whole centimetres, some of which truncation would move
        {35.1f, 3510}, {10.02f, 1002}, {100.25f, 10025}, {0.0f, 0}, {-0.0f, 0}, {-35.1f, -3510},
        // 120 ft, and others between centimetres
        {36.576f, 3658}, {-36.576f, -3658}, {0.004f, 0}, {0.006f, 1}, {82999.75f, 8299975},
    };
    for (auto frame : {MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT
#if AP_TERRAIN_AVAILABLE
                       , MAV_FRAME_GLOBAL_TERRAIN_ALT
#endif
         }) {
        item.frame = frame;
        for (const auto &c : cases) {
            item.z = c.z;
            AP_Mission::Mission_Command cmd {};
            ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
            EXPECT_EQ(cmd.content.location.alt, c.cm) << c.z;
            EXPECT_FALSE(cmd.has_extension);
            mavlink_mission_item_int_t result {};
            ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
            EXPECT_EQ(result.frame, frame);
            EXPECT_EQ(result.x, item.x);
            EXPECT_EQ(result.y, item.y);
            EXPECT_FLOAT_EQ(result.z, c.cm * 0.01f);
        }
    }
}

TEST(MissionStorage, DownloadOnlyOptions)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_DO_FENCE_ENABLE;
    item.param1 = 1;
    AP_Mission::Mission_Command cmd {};
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_FALSE(cmd.has_extension);
    item.param2 = 3;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.p1, 1);
    mavlink_mission_item_int_t result {};
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.param2, 3);
    item = {};
    item.command = MAV_CMD_NAV_LAND;
    item.param1 = 15.25f;
    item.param4 = -1;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.extension.required_blocks(cmd.id), 1);
    item.param2 = 2;
    item.param4 = -111.25f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.extension.required_blocks(cmd.id), 2);
    EXPECT_TRUE(cmd.content.location.loiter_ccw);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 15.25f);
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.param2, 2);
    EXPECT_FLOAT_EQ(result.param4, -111.25f);
}

TEST(MissionStorage, LoiterUnlimitedYaw)
{
    const struct {
        float radius;
        float yaw;
        bool extended;
    } cases[] {
        {0, 45, true},
        {0, 270, true},
        {0, 135.5f, true},
        {-50.25f, -90.25f, true},
        // an explicit zero is stored like a legacy item, which has no yaw
        {-120, 0, false},
        // NaN asks for the vehicle's default yaw and fits in the base record
        {-120, NAN, false},
    };
    AP_Mission &mission = mission_holder.mission;
    mission.init();
    ASSERT_TRUE(mission.clear());
    for (const auto &c : cases) {
        mavlink_mission_item_int_t item {};
        item.command = MAV_CMD_NAV_LOITER_UNLIM;
        item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        item.param3 = c.radius;
        item.param4 = c.yaw;
        item.x = -353632621;
        item.y = 1491652374;
        item.z = 100;
        AP_Mission::Mission_Command cmd {};
        ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
        EXPECT_EQ(cmd.has_extension, c.extended);
        ASSERT_TRUE(mission.add_cmd(cmd));
    }

    // read the items back from storage, as after a reboot
    mission.init();
    ASSERT_EQ(mission.num_commands(), ARRAY_SIZE(cases) + 1);
    for (uint8_t i = 0; i < ARRAY_SIZE(cases); i++) {
        SCOPED_TRACE(i);
        AP_Mission::Mission_Command cmd {};
        ASSERT_TRUE(mission.read_cmd_from_storage(i + 1, cmd));
        mavlink_mission_item_int_t result {};
        ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
        EXPECT_EQ(result.command, MAV_CMD_NAV_LOITER_UNLIM);
        EXPECT_FLOAT_EQ(result.param3, cases[i].radius);
        if (isnan(cases[i].yaw)) {
            EXPECT_TRUE(isnan(result.param4));
        } else {
            EXPECT_FLOAT_EQ(result.param4, cases[i].yaw);
        }
    }
    EXPECT_TRUE(mission.clear());
}

TEST(MissionStorage, PrecisionBlocks)
{
    mavlink_mission_item_int_t item {};
    AP_Mission::Mission_Command cmd {};
    item.command = MAV_CMD_NAV_SPLINE_WAYPOINT;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    item.param1 = 0.75f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(cmd.get_loiter_time_ms(), 750U);
    EXPECT_TRUE(cmd.extension.valid(item.command));
    EXPECT_EQ(Extension::blocks(item.command), 1);

    item.command = MAV_CMD_NAV_ATTITUDE_TIME;
    item.param1 = 3;
    item.param2 = -0.0f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    item.param2 = -0.25f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(Extension::blocks(item.command), 2);
    EXPECT_FLOAT_EQ(cmd.precise_param(2, 0), -0.25f);
}

TEST(MissionStorage, GuidedLimits)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_DO_GUIDED_LIMITS;
    AP_Mission::Mission_Command cmd {};
    for (float timeout : {0.0f, 1.0f, 65535.0f}) {
        item.param1 = timeout;
        ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
        EXPECT_FALSE(cmd.has_extension);
        EXPECT_FLOAT_EQ(cmd.precise_p1(), timeout);
        EXPECT_EQ(cmd.guided_timeout_ms(), uint32_t(timeout) * 1000U);
    }
    item.param1 = 0.75f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(cmd.p1, 0);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 0.75f);
    EXPECT_EQ(cmd.guided_timeout_ms(), 750U);
    EXPECT_TRUE(cmd.extension.valid(cmd.id));
    item.param1 = 0.0005f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 0.0005f);
    EXPECT_EQ(cmd.guided_timeout_ms(), 1U);
}

TEST(MissionStorage, AltitudeWaitInterval)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_NAV_ALTITUDE_WAIT;
    AP_Mission::Mission_Command cmd {};
    item.param3 = 10;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 10);
    item.param3 = 0.75f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 0);
    EXPECT_FLOAT_EQ(cmd.precise_scalar(cmd.content.altitude_wait.wiggle_time), 0.75f);
    item.param3 = 2.25f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 2);
    item.param3 = 0;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 0);
}

TEST(MissionStorage, LegacyCentimetres)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_DO_ENGINE_CONTROL;
    item.param1 = 1;
    AP_Mission::Mission_Command cmd {};
    // every centimetre survives a download and another upload
    for (uint32_t cm = 0; cm <= UINT16_MAX; cm++) {
        item.param3 = cm * 0.01f;
        ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
        ASSERT_EQ(cmd.content.do_engine_control.height_delay_cm, uint16_t(item.param3 * 100));
        mavlink_mission_item_int_t result {};
        ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
        ASSERT_FLOAT_EQ(result.param3, item.param3);
    }
    item.param3 = 0.005f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.content.do_engine_control.height_delay_cm, 0);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_FLOAT_EQ(cmd.precise_scalar(cmd.content.do_engine_control.height_delay_cm * 0.01f), 0.005f);
}

TEST(MissionStorage, ScalarExecution)
{
    mavlink_mission_item_int_t item {};
    AP_Mission::Mission_Command cmd {};
    item.command = MAV_CMD_DO_SET_RESUME_REPEAT_DIST;
    item.param1 = 0.75f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.p1, 0);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 0.75f);

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    item = {};
    item.command = MAV_CMD_NAV_PAYLOAD_PLACE;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
    item.param1 = 0.005f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.p1, 0);
    EXPECT_FLOAT_EQ(cmd.payload_descent_m(), 0.005f);
    item.param1 = 0;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    EXPECT_FLOAT_EQ(cmd.payload_descent_m(), 0);
#endif

#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    item = {};
    item.command = MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET;
    item.z = -1.125f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FLOAT_EQ(cmd.precise_scalar(cmd.content.wpnext_offset.yaw_offset_cd * 0.01f), -1.125f);
#endif
}

TEST(MissionStorage, GimbalModes)
{
    mavlink_mission_item_int_t item {};
    AP_Mission::Mission_Command cmd {};
    item.command = MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW;
    item.param1 = 100;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(cmd.has_extension);
    item.param1 = 90.25f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.content.gimbal_manager_pitchyaw.pitch_angle_deg, 90);
    EXPECT_FLOAT_EQ(cmd.precise_param(1, 0), 90.25f);
    item.param1 = item.param2 = item.param3 = item.param4 = NAN;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID);
    item.x = GIMBAL_MANAGER_FLAGS_NEUTRAL;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_TRUE(cmd.extension.valid(item.command));
    item.x = 256;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM5_X);
}
#endif
#endif

AP_GTEST_MAIN()
