#include <AP_gtest.h>

#include <AP_Mission/AP_Mission.h>
#include <GCS_MAVLink/GCS_Dummy.h>

#include <map>
#include <vector>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if AP_MISSION_ENABLED && AP_MISSION_INDEX_ENABLED

namespace {

using Index = AP_Mission_Index;
using Item = AP_Mission_Index::Item;
using Result = AP_Mission_Index::Result;
using Failure = AP_Mission_Index::Failure;

const int32_t LAT = -353632621;
const int32_t LNG = 1491652374;

Location where(float north_m, int32_t alt_cm = 1000)
{
    Location loc {LAT, LNG, alt_cm, Location::AltFrame::ABOVE_HOME};
    loc.offset(north_m, 0);
    return loc;
}

Item item(uint16_t id, float north_m = 0, int32_t alt_cm = 1000)
{
    Item i {};
    i.id = id;
    i.has_location = true;
    i.loc = where(north_m, alt_cm);
    i.takeoff = id == MAV_CMD_NAV_TAKEOFF || id == MAV_CMD_NAV_VTOL_TAKEOFF;
    return i;
}

Item no_location(uint16_t id)
{
    Item i {};
    i.id = id;
    return i;
}

// a mission whose reads can be made to fail
class Mission : public Index::Reader {
public:
    Mission() { items.push_back(item(MAV_CMD_NAV_WAYPOINT)); }  // home

    bool read(uint16_t index, Item &out) const override {
        auto it = fails.find(index);
        if (it != fails.end() && it->second != 0) {
            if (it->second > 0) {
                it->second--;
            }
            return false;
        }
        if (index >= items.size()) {
            return false;
        }
        out = items[index];
        return true;
    }

    uint16_t total() const { return items.size(); }

    std::vector<Item> items;
    // reads of a command that fail: a count, or -1 for always
    mutable std::map<uint16_t, int> fails;
};

// run the index until nothing more can be done at this time
void build(Index &index, const Mission &m, uint32_t now_ms = 0)
{
    while (index.update(m, m.total(), now_ms, 7) > 0) {
    }
}

// waypoint and landing command pairs, with leg lengths in metres
void add_legs(Mission &m, const std::vector<float> &legs)
{
    for (float leg : legs) {
        m.items.push_back(item(MAV_CMD_NAV_WAYPOINT, 0));
        m.items.push_back(item(MAV_CMD_NAV_VTOL_LAND, leg));
    }
}

}  // namespace

TEST(MissionIndex, CountsCommands)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    m.items.push_back(no_location(MAV_CMD_DO_LAND_START));
    m.items.push_back(item(MAV_CMD_NAV_TAKEOFF, 0, 0));
    m.items.push_back(item(MAV_CMD_NAV_LAND));
    Index index {};
    EXPECT_EQ(index.find(MAV_CMD_DO_LAND_START, m.total()), Result::PENDING);
    build(index, m);
    EXPECT_TRUE(index.complete(m.total()));
    EXPECT_EQ(index.find(MAV_CMD_DO_LAND_START, m.total()), Result::FOUND);
    EXPECT_EQ(index.find(MAV_CMD_NAV_LAND, m.total()), Result::FOUND);
    EXPECT_EQ(index.find(MAV_CMD_NAV_VTOL_LAND, m.total()), Result::NOT_FOUND);
    EXPECT_EQ(index.find(MAV_CMD_DO_JUMP, m.total()), Result::FAILED);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FOUND);
    EXPECT_EQ(index.terrain_alt(m.total()), Result::NOT_FOUND);
}

TEST(MissionIndex, UpdateIsBounded)
{
    Mission m;
    for (int i = 0; i < 100; i++) {
        m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    }
    Index index {};
    EXPECT_EQ(index.update(m, m.total(), 0, 16), 16);
    EXPECT_FALSE(index.complete(m.total()));
    EXPECT_EQ(index.find(MAV_CMD_NAV_LAND, m.total()), Result::PENDING);
}

// the shortest leg is the last one, whatever the number of legs
TEST(MissionIndex, ShortestLegIsLast)
{
    for (unsigned legs : {1U, 15U, 16U, 17U, 40U}) {
        Mission m;
        std::vector<float> lengths(legs, 100.0f);
        lengths.back() = 1.0f;
        add_legs(m, lengths);
        Index index {};
        build(index, m);
        float leg = -1;
        ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND) << legs;
        EXPECT_NEAR(leg, 1.0f, 0.1f) << legs;
    }
}

TEST(MissionIndex, PartialBuildDoesNotAnswerShortestLeg)
{
    Mission m;
    add_legs(m, {100.0f, 100.0f, 1.0f});
    Index index {};
    index.update(m, m.total(), 0, 4);   // the first two legs
    float leg;
    EXPECT_EQ(index.shortest_land_leg(m.total(), leg), Result::PENDING);
    build(index, m);
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 1.0f, 0.1f);
}

TEST(MissionIndex, NoLegWithoutWaypointBefore)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_TAKEOFF));
    m.items.push_back(item(MAV_CMD_NAV_LAND, 50));
    Index index {};
    build(index, m);
    float leg;
    EXPECT_EQ(index.shortest_land_leg(m.total(), leg), Result::NOT_FOUND);
    EXPECT_EQ(index.find(MAV_CMD_NAV_LAND, m.total()), Result::FOUND);
}

TEST(MissionIndex, ListsOverflowIsFlagged)
{
    for (auto kind : {MAV_CMD_DO_LAND_START, MAV_CMD_DO_RETURN_PATH_START}) {
        const bool land_start = kind == MAV_CMD_DO_LAND_START;
        Mission m;
        for (unsigned i = 0; i < AP_MISSION_INDEX_LIST_MAX; i++) {
            m.items.push_back(no_location(kind));
        }
        Index index {};
        build(index, m);
        uint16_t bad;
        EXPECT_EQ(index.failure(bad), Failure::NONE);
        EXPECT_EQ((land_start ? index.land_starts() : index.return_paths()).count, AP_MISSION_INDEX_LIST_MAX);

        // one more than fits
        m.items.push_back(no_location(kind));
        build(index, m);
        // callers scan the mission instead, so this is not a failure
        EXPECT_EQ(index.failure(bad), Failure::NONE);
        EXPECT_TRUE((land_start ? index.land_starts() : index.return_paths()).overflow);
        EXPECT_EQ(index.find(kind, m.total()), Result::FOUND);

        // removing one while the list is incomplete cannot be followed, so it is rebuilt
        const Item old_item = m.items[3];
        m.items[3] = item(MAV_CMD_NAV_WAYPOINT);
        index.replace(m, 3, old_item, m.items[3]);
        EXPECT_FALSE(index.complete(m.total()));
        build(index, m);
        EXPECT_EQ(index.failure(bad), Failure::NONE);
        EXPECT_EQ((land_start ? index.land_starts() : index.return_paths()).count, AP_MISSION_INDEX_LIST_MAX);
    }
}

TEST(MissionIndex, ReplacedMarkerKeepsMissionOrder)
{
    Mission m;
    for (unsigned i = 1; i <= 10; i++) {
        m.items.push_back(item(MAV_CMD_NAV_WAYPOINT, 10 * i));
    }
    m.items[3] = no_location(MAV_CMD_DO_LAND_START);
    m.items[9] = no_location(MAV_CMD_DO_LAND_START);
    Index index {};
    build(index, m);
    ASSERT_EQ(index.land_starts().count, 2);

    const Item old_item = m.items[6];
    m.items[6] = no_location(MAV_CMD_DO_LAND_START);
    index.replace(m, 6, old_item, m.items[6]);
    ASSERT_EQ(index.land_starts().count, 3);
    EXPECT_EQ(index.land_starts().item[0], 3);
    EXPECT_EQ(index.land_starts().item[1], 6);
    EXPECT_EQ(index.land_starts().item[2], 9);
}

// a failed read is not a missing command
TEST(MissionIndex, OneOffReadFailureIsRetried)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_TAKEOFF, 0, 0));
    m.fails[1] = 1;
    Index index {};
    EXPECT_EQ(index.update(m, m.total(), 0, 16), 0);
    EXPECT_FALSE(index.complete(m.total()));
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::PENDING);
    // not before the retry time
    EXPECT_EQ(index.update(m, m.total(), 500, 16), 0);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::PENDING);
    EXPECT_EQ(index.update(m, m.total(), 1000, 16), 1);
    EXPECT_TRUE(index.complete(m.total()));
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FOUND);
    uint16_t bad;
    EXPECT_EQ(index.failure(bad), Failure::NONE);
}

TEST(MissionIndex, PersistentReadFailureIsReportedThenRecovers)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    m.items.push_back(item(MAV_CMD_NAV_TAKEOFF, 0, 0));
    m.fails[2] = -1;
    Index index {};
    uint32_t now = 0;
    uint16_t bad = 0;
    for (int tries = 0; tries < 3; tries++) {
        EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::PENDING);
        index.update(m, m.total(), now, 16);
        now += 1000;
    }
    EXPECT_EQ(index.failure(bad), Failure::UNREADABLE_ITEM);
    EXPECT_EQ(bad, 2);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FAILED);
    // later attempts are less frequent
    EXPECT_EQ(index.update(m, m.total(), now + 100, 16), 0);
    // the storage comes back
    m.fails.clear();
    now += 5000;
    EXPECT_EQ(index.update(m, m.total(), now, 16), 1);
    EXPECT_EQ(index.failure(bad), Failure::NONE);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FOUND);
}

// a leg whose waypoint cannot be read is not treated as absent
TEST(MissionIndex, UnreadableLegEndpointIsRetried)
{
    Mission m;
    add_legs(m, {100.0f, 1.0f});
    m.fails[3] = 1;     // the waypoint before the second landing
    Index index {};
    build(index, m);
    float leg;
    EXPECT_EQ(index.shortest_land_leg(m.total(), leg), Result::PENDING);
    EXPECT_FALSE(index.complete(m.total()));
    build(index, m, 1000);
    EXPECT_TRUE(index.complete(m.total()));
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 1.0f, 0.1f);
}

TEST(MissionIndex, ReplaceFollowsSingleEdits)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    Index index {};
    build(index, m);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::NOT_FOUND);

    const Item waypoint = m.items[2];
    m.items[2] = item(MAV_CMD_NAV_TAKEOFF, 0, 0);
    index.replace(m, 2, waypoint, m.items[2]);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FOUND);
    EXPECT_EQ(index.find(MAV_CMD_NAV_TAKEOFF, m.total()), Result::FOUND);

    const Item takeoff = m.items[2];
    m.items[2] = waypoint;
    index.replace(m, 2, takeoff, waypoint);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::NOT_FOUND);
    EXPECT_EQ(index.find(MAV_CMD_NAV_TAKEOFF, m.total()), Result::NOT_FOUND);
}

TEST(MissionIndex, ReplaceIgnoresCommandsNotIndexedYet)
{
    Mission m;
    for (int i = 0; i < 40; i++) {
        m.items.push_back(item(MAV_CMD_NAV_WAYPOINT));
    }
    Index index {};
    index.update(m, m.total(), 0, 10);
    const Item waypoint = m.items[30];
    m.items[30] = item(MAV_CMD_NAV_TAKEOFF, 0, 0);
    index.replace(m, 30, waypoint, m.items[30]);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::PENDING);
    build(index, m);
    EXPECT_EQ(index.zero_alt_takeoff(m.total()), Result::FOUND);
}

TEST(MissionIndex, ShortestLegFollowsEdits)
{
    Mission m;
    add_legs(m, {100.0f, 50.0f, 80.0f});    // items 1/2, 3/4, 5/6
    Index index {};
    build(index, m);
    float leg;
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 50.0f, 0.1f);

    // the waypoint before the longest leg moves close to its landing
    Item old_item = m.items[5];
    m.items[5].loc = where(79.0f);
    index.replace(m, 5, old_item, m.items[5]);
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 1.0f, 0.1f);

    // the waypoint before the shortest leg moves away from it
    old_item = m.items[5];
    m.items[5].loc = where(0);
    index.replace(m, 5, old_item, m.items[5]);
    old_item = m.items[3];
    m.items[3].loc = where(-1000.0f);
    index.replace(m, 3, old_item, m.items[3]);
    build(index, m);
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 80.0f, 0.1f);

    // the landing that ends the shortest leg is replaced by a waypoint
    old_item = m.items[6];
    m.items[6] = item(MAV_CMD_NAV_WAYPOINT);
    index.replace(m, 6, old_item, m.items[6]);
    build(index, m);
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 100.0f, 0.1f);
}

TEST(MissionIndex, ReplaceFailureRebuilds)
{
    Mission m;
    add_legs(m, {100.0f, 50.0f});
    Index index {};
    build(index, m);
    // the item after the one written cannot be read
    const Item old_item = m.items[1];
    m.items[1].loc = where(10.0f);
    m.fails[2] = 1;
    index.replace(m, 1, old_item, m.items[1]);
    EXPECT_FALSE(index.complete(m.total()));
    build(index, m, 1000);
    float leg;
    ASSERT_EQ(index.shortest_land_leg(m.total(), leg), Result::FOUND);
    EXPECT_NEAR(leg, 50.0f, 0.1f);
}

TEST(MissionIndex, ResetStartsOver)
{
    Mission m;
    m.items.push_back(item(MAV_CMD_NAV_LAND));
    Index index {};
    build(index, m);
    EXPECT_EQ(index.find(MAV_CMD_NAV_LAND, m.total()), Result::FOUND);
    index.reset();
    EXPECT_EQ(index.find(MAV_CMD_NAV_LAND, m.total()), Result::PENDING);
    EXPECT_EQ(index.next(), 1);
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_INDEX_ENABLED

AP_GTEST_MAIN()
