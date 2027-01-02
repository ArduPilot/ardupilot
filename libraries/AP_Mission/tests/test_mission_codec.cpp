#include <AP_gtest.h>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Mission/AP_Mission_Codec.h>
#include <AP_Terrain/AP_Terrain.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
#if AP_TERRAIN_AVAILABLE
AP_Terrain terrain;
#endif // AP_TERRAIN_AVAILABLE

GCS_Dummy _gcs;

// AP_Mission is a singleton the rest of the library expects to exist
class DummyMissionHolder {
public:
    // callbacks AP_Mission needs; these tests don't run a mission
    bool start_command(const AP_Mission::Mission_Command& cmd) { return false; }
    bool verify_command(const AP_Mission::Mission_Command& cmd) { return false; }
    void exit_mission() {}
    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::verify_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::exit_mission, void)};
};
static DummyMissionHolder mission_holder;

using Codec = AP_Mission_Codec;
using Store = AP_Mission_SlotStore;

TEST(MissionCodec, CodeTable)
{
    // every code fits a slot, and the reserved slot types aren't codes
    for (uint16_t code = 0; code < 256; code++) {
        const int16_t size = Codec::payload_size(code);
        if (!Store::is_item_code(code)) {
            EXPECT_EQ(size, -1) << "code " << code;
            continue;
        }
        if (size >= 0) {
            EXPECT_LE(size, int16_t(Codec::MAX_PAYLOAD)) << "code " << code;
        }
    }
    EXPECT_EQ(Codec::payload_size(Codec::CODE_RAW), 16);
}

// make a mission item with this command and param1, and fixed values in
// the other fields
static mavlink_mission_item_int_t make_packet(uint16_t command, float p1)
{
    mavlink_mission_item_int_t packet {};
    packet.command = command;
    packet.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    packet.param1 = p1;
    packet.param2 = 2;
    packet.param3 = 3;
    packet.param4 = 1;
    packet.x = -353632611;
    packet.y = 1491652299;
    packet.z = 58.5;
    if (command == MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW) {
        // z is a gimbal id, and is refused if it isn't a whole number
        packet.z = 1;
    }
    return packet;
}

// check that two mission items have the same contents
static void expect_same(const mavlink_mission_item_int_t &a, const mavlink_mission_item_int_t &b, uint16_t command)
{
    EXPECT_EQ(a.command, b.command) << "command " << command;
    EXPECT_EQ(a.frame, b.frame) << "command " << command;
    EXPECT_FLOAT_EQ(a.param1, b.param1) << "command " << command;
    EXPECT_FLOAT_EQ(a.param2, b.param2) << "command " << command;
    EXPECT_FLOAT_EQ(a.param3, b.param3) << "command " << command;
    EXPECT_FLOAT_EQ(a.param4, b.param4) << "command " << command;
    EXPECT_EQ(a.x, b.x) << "command " << command;
    EXPECT_EQ(a.y, b.y) << "command " << command;
    EXPECT_FLOAT_EQ(a.z, b.z) << "command " << command;
}

// the codes of commands which some builds can't run are still in the
// table, so those builds can read a mission which uses them
TEST(MissionCodec, CodesOfOptionalCommands)
{
    EXPECT_EQ(Codec::payload_size(0x22), 12);   // DO_SET_ROI
    EXPECT_EQ(Codec::payload_size(0x40), 12);   // DO_MOUNT_CONTROL
    EXPECT_EQ(Codec::payload_size(0x52), 10);   // NAV_SCRIPT_TIME
    EXPECT_EQ(Codec::payload_size(0x5D), 7);    // DO_SET_ROI_WPNEXT_OFFSET
}

/*
  every command the MAVLink parser accepts has a code of its own, and
  comes back from storage exactly as it went in
 */
TEST(MissionCodec, EveryAcceptedCommandRoundTrips)
{
    uint16_t accepted = 0;
    uint16_t with_p1_variant = 0;
    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        for (const bool with_p1 : { false, true }) {
            const mavlink_mission_item_int_t packet = make_packet(command, with_p1 ? 1 : 0);
            AP_Mission::Mission_Command cmd;
            if (AP_Mission::mavlink_int_to_mission_cmd(packet, cmd) != MAV_MISSION_ACCEPTED) {
                continue;
            }
            if (!with_p1) {
                accepted++;
            }

            uint8_t code;
            uint8_t payload[Codec::MAX_PAYLOAD];
            uint8_t len;
            ASSERT_TRUE(Codec::encode(cmd, code, payload, len)) << "command " << command;
            EXPECT_NE(code, uint8_t(Codec::CODE_RAW)) << "command " << command << " has no code";
            EXPECT_EQ(len, Codec::payload_size(code)) << "command " << command;
            if (with_p1 && cmd.p1 != 0) {
                with_p1_variant++;
            }

            AP_Mission::Mission_Command decoded;
            ASSERT_TRUE(Codec::decode(code, payload, len, decoded)) << "command " << command;
            decoded.index = cmd.index;
            EXPECT_EQ(decoded.id, cmd.id);
            EXPECT_EQ(decoded.p1, cmd.p1) << "command " << command;
            EXPECT_EQ(decoded.type_specific_bits, cmd.type_specific_bits) << "command " << command;

            mavlink_mission_item_int_t out_a {}, out_b {};
            ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, out_a)) << "command " << command;
            ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(decoded, out_b)) << "command " << command;
            expect_same(out_a, out_b, command);

            // a payload in a bigger slot decodes the same; one short of
            // the code's size is refused
            uint8_t big[64] {};
            memcpy(big, payload, len);
            AP_Mission::Mission_Command decoded2;
            ASSERT_TRUE(Codec::decode(code, big, sizeof(big), decoded2));
            EXPECT_EQ(decoded2.p1, decoded.p1);
            if (len > 0) {
                EXPECT_FALSE(Codec::decode(code, payload, len - 1, decoded2));
            }
        }
    }
    // the same set of commands as the parser's switch statement
    EXPECT_GE(accepted, 60U);
    EXPECT_GT(with_p1_variant, 20U);
}

TEST(MissionCodec, WaypointWithoutDelayIsSmaller)
{
    AP_Mission::Mission_Command cmd {};
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location.lat = 1;
    uint8_t code0, code1, payload[Codec::MAX_PAYLOAD], len0, len1;
    ASSERT_TRUE(Codec::encode(cmd, code0, payload, len0));
    cmd.p1 = 5;
    ASSERT_TRUE(Codec::encode(cmd, code1, payload, len1));
    EXPECT_NE(code0, code1);
    EXPECT_EQ(len0, 12);
    EXPECT_EQ(len1, 14);
}

TEST(MissionCodec, RawFallback)
{
    // a command with no p1 in its code, given one anyway, keeps it
    AP_Mission::Mission_Command cmd {};
    cmd.id = MAV_CMD_DO_JUMP;
    cmd.p1 = 7;
    cmd.content.jump.target = 3;
    cmd.content.jump.num_times = 2;
    uint8_t code, payload[Codec::MAX_PAYLOAD], len;
    ASSERT_TRUE(Codec::encode(cmd, code, payload, len));
    EXPECT_EQ(code, uint8_t(Codec::CODE_RAW));
    AP_Mission::Mission_Command decoded;
    ASSERT_TRUE(Codec::decode(code, payload, len, decoded));
    EXPECT_EQ(decoded.id, MAV_CMD_DO_JUMP);
    EXPECT_EQ(decoded.p1, 7);
    EXPECT_EQ(decoded.content.jump.target, 3);
    EXPECT_EQ(decoded.content.jump.num_times, 2);

    // unknown codes don't decode
    EXPECT_FALSE(Codec::decode(0xFC, payload, len, decoded));
}

AP_GTEST_MAIN()
