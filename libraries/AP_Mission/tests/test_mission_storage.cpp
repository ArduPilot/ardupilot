#include <AP_gtest.h>
#include <AP_Mission/AP_Mission.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if AP_MISSION_ENABLED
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
    record.pack_location16(MAV_CMD_CONDITION_GATE, 0, location);
    EXPECT_EQ(record.id(), MAV_CMD_CONDITION_GATE);
    ASSERT_TRUE(record.unpack_location16(param, result, nullptr));
    EXPECT_EQ(param, 0);
    EXPECT_EQ(memcmp(location, result, sizeof(location)), 0);

    record.pack_location16(MAV_CMD_CONDITION_GATE, UINT16_MAX, location);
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
    EXPECT_FALSE(cmd.extension.valid(item.command, 2));
    EXPECT_TRUE(cmd.extension.valid(item.command, 3));
    EXPECT_EQ(cmd.get_loiter_time_ms(), 750U);
    EXPECT_FLOAT_EQ(cmd.waypoint_acceptance_m(), item.param2);
    EXPECT_FLOAT_EQ(cmd.waypoint_passby_m(), item.param3);
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.param1, item.param1);
    EXPECT_FLOAT_EQ(result.param2, item.param2);
    EXPECT_FLOAT_EQ(result.param3, item.param3);
    EXPECT_FLOAT_EQ(result.param4, item.param4);

    item.param2 = -1;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM2);
    item.param2 = 0;
    item.param3 = 65536;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM3);
}

TEST(MissionStorage, WireAltitude)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.x = -353629381;
    item.y = 1491650857;
    AP_Mission::Mission_Command cmd {};
    mavlink_mission_item_int_t result {};
    for (auto frame : {MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT
#if AP_TERRAIN_AVAILABLE
                       , MAV_FRAME_GLOBAL_TERRAIN_ALT
#endif
         }) {
        item.frame = frame;
        for (float z : {0.0f, -0.0f, 100.25f, -1.125f, 0.005f, 82999.75f}) {
            item.z = z;
            ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
            EXPECT_FALSE(cmd.has_extension);
            EXPECT_EQ(cmd.content.location.alt, int32_t(z * 100.0f));
            const float legacy = cmd.content.location.alt * 0.01f;
            EXPECT_EQ(cmd.wire_altitude_bits() != 0, memcmp(&z, &legacy, sizeof(z)) != 0);
            ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
            EXPECT_EQ(result.frame, frame);
            EXPECT_EQ(result.x, item.x);
            EXPECT_EQ(result.y, item.y);
            EXPECT_EQ(memcmp(&result.z, &z, sizeof(z)), 0);
        }
    }

    item.param1 = 1.75f;
    item.param2 = 3.25f;
    item.param3 = 2.5f;
    item.param4 = 90.125f;
    item.z = -1.125f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(cmd.content.location.alt, -112);
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.z, -1.125f);
    EXPECT_FLOAT_EQ(result.param4, 90.125f);
    cmd.content.location.alt = 375;
    EXPECT_EQ(cmd.wire_altitude_bits(), 0U);
    ASSERT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmd, result));
    EXPECT_FLOAT_EQ(result.z, 3.75f);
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
    EXPECT_FALSE(cmd.extension.valid(item.command, 3));
    EXPECT_TRUE(cmd.extension.valid(item.command, 4));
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
    EXPECT_EQ(cmd.p1, 1);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 0.75f);
    EXPECT_EQ(cmd.guided_timeout_ms(), 750U);
    EXPECT_FALSE(cmd.extension.valid(cmd.id, 4));
    EXPECT_TRUE(cmd.extension.valid(cmd.id, 5));
    item.param1 = 0.0005f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.p1, 1);
    EXPECT_FLOAT_EQ(cmd.precise_p1(), 0.0005f);
    EXPECT_EQ(cmd.guided_timeout_ms(), 1U);
    item.param1 = -1;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM1);
    item.param1 = 65536;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM1);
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
    // a sub-second interval must stay positive in the base record
    item.param3 = 0.75f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 1);
    EXPECT_FLOAT_EQ(cmd.precise_scalar(cmd.content.altitude_wait.wiggle_time), 0.75f);
    item.param3 = 2.25f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.content.altitude_wait.wiggle_time, 3);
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
    // Every legacy centimetre must survive download/reupload without
    // changing the integer value or consuming a precision block.
    for (uint32_t cm = 0; cm <= UINT16_MAX; cm++) {
        item.param3 = cm * 0.01f;
        ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
        ASSERT_FALSE(cmd.has_extension);
        ASSERT_EQ(cmd.content.do_engine_control.height_delay_cm, cm);
    }
    item.param3 = 0.005f;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(cmd.content.do_engine_control.height_delay_cm, 1);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_FLOAT_EQ(cmd.precise_scalar(cmd.content.do_engine_control.height_delay_cm * 0.01f), 0.005f);
    item.param3 = 656;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM3);
    item.command = MAV_CMD_NAV_ALTITUDE_WAIT;
    item.param3 = 256;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM3);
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
    EXPECT_EQ(cmd.p1, 1);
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
    EXPECT_GT(cmd.content.gimbal_manager_pitchyaw.pitch_angle_deg, 90);
    item.param1 = item.param2 = item.param3 = item.param4 = NAN;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID);
    item.x = GIMBAL_MANAGER_FLAGS_NEUTRAL;
    ASSERT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_ACCEPTED);
    ASSERT_TRUE(cmd.has_extension);
    EXPECT_TRUE(cmd.extension.valid(item.command, 4));
    item.x = 256;
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_INVALID_PARAM5_X);
}
#endif

TEST(MissionStorage, GateRequiresSupportedVehicle)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_CONDITION_GATE;
    item.frame = MAV_FRAME_GLOBAL;
    AP_Mission::Mission_Command cmd {};
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_UNSUPPORTED);
}
#endif

AP_GTEST_MAIN()
