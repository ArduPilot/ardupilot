#include "AP_Mission_Codec.h"

#include <string.h>

static_assert(sizeof(AP_Mission_PackedLocation) == 12, "PackedLocation must be 12 bytes");

using Encoding = AP_Mission_Codec::Encoding;
using MC = AP_Mission;

#define CONTENT(code, cmd, type) { code, cmd, Encoding::CONTENT, sizeof(MC::type) }
#define CONTENT_P1(code, cmd, type) { code, cmd, Encoding::CONTENT_P1, sizeof(MC::type) }
#define P1(code, cmd) { code, cmd, Encoding::P1, 0 }
#define NONE(code, cmd) { code, cmd, Encoding::NONE, 0 }
// a location command gets two codes: without p1 (meaning p1 is 0) and with it
#define LOCATION(code, cmd) \
    { code, cmd, Encoding::LOCATION, 0 }, \
    { code+1, cmd, Encoding::LOCATION_P1, 0 }

/*
  The item codes.  These are stored in vehicles: never renumber or
  reuse a code.  0x00 and 0xFD-0xFF are slot types, not item codes.

  Every code is in every build, even if the build can't run the command:
  a stored mission must still be readable after changing firmware.
 */

// these commands are deprecated, so a build may not have their names
static constexpr uint16_t CMD_DO_SET_ROI = 201;
static constexpr uint16_t CMD_DO_MOUNT_CONTROL = 205;

// nor may it have the structs for these
static constexpr uint8_t NAV_SCRIPT_TIME_SIZE = 10;
static constexpr uint8_t ROI_WPNEXT_OFFSET_SIZE = 7;
#if AP_EXTERNAL_BINDING_ENABLED
static_assert(sizeof(AP_Mission::nav_script_time_Command) == NAV_SCRIPT_TIME_SIZE, "stored size must not change");
#endif // AP_EXTERNAL_BINDING_ENABLED
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
static_assert(sizeof(AP_Mission::ROI_WPNext_Offset_Command) == ROI_WPNEXT_OFFSET_SIZE, "stored size must not change");
#endif // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

static const AP_Mission_Codec::CodeInfo codes[] {
    { AP_Mission_Codec::CODE_RAW, 0, Encoding::RAW, 12 },

    LOCATION(0x02, MAV_CMD_NAV_WAYPOINT),
    LOCATION(0x04, MAV_CMD_NAV_LOITER_UNLIM),
    LOCATION(0x06, MAV_CMD_NAV_LOITER_TURNS),
    LOCATION(0x08, MAV_CMD_NAV_LOITER_TIME),
    LOCATION(0x0A, MAV_CMD_NAV_LAND),
    LOCATION(0x0C, MAV_CMD_NAV_TAKEOFF),
    LOCATION(0x0E, MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT),
    LOCATION(0x10, MAV_CMD_NAV_LOITER_TO_ALT),
    LOCATION(0x12, MAV_CMD_NAV_ARC_WAYPOINT),
    LOCATION(0x14, MAV_CMD_NAV_SPLINE_WAYPOINT),
    LOCATION(0x16, MAV_CMD_NAV_GUIDED_ENABLE),
    LOCATION(0x18, MAV_CMD_DO_SET_HOME),
    LOCATION(0x1A, MAV_CMD_DO_RETURN_PATH_START),
    LOCATION(0x1C, MAV_CMD_DO_LAND_START),
    LOCATION(0x1E, MAV_CMD_DO_GO_AROUND),
    LOCATION(0x20, MAV_CMD_DO_SET_ROI_LOCATION),
    LOCATION(0x22, CMD_DO_SET_ROI),
    LOCATION(0x24, MAV_CMD_NAV_VTOL_TAKEOFF),
    LOCATION(0x26, MAV_CMD_NAV_VTOL_LAND),
    LOCATION(0x28, MAV_CMD_NAV_PAYLOAD_PLACE),

    NONE(0x30, MAV_CMD_NAV_RETURN_TO_LAUNCH),
    CONTENT(0x31, MAV_CMD_NAV_DELAY, Navigation_Delay_Command),
    CONTENT(0x32, MAV_CMD_CONDITION_DELAY, Conditional_Delay_Command),
    CONTENT(0x33, MAV_CMD_CONDITION_DISTANCE, Conditional_Distance_Command),
    CONTENT(0x34, MAV_CMD_CONDITION_YAW, Yaw_Command),
    CONTENT(0x35, MAV_CMD_DO_JUMP, Jump_Command),
    CONTENT(0x36, MAV_CMD_DO_JUMP_TAG, Jump_Command),
    CONTENT(0x37, MAV_CMD_JUMP_TAG, Jump_Command),
    CONTENT(0x38, MAV_CMD_DO_CHANGE_SPEED, Change_Speed_Command),
    CONTENT(0x39, MAV_CMD_DO_SET_RELAY, Set_Relay_Command),
    CONTENT(0x3A, MAV_CMD_DO_REPEAT_RELAY, Repeat_Relay_Command),
    CONTENT(0x3B, MAV_CMD_DO_SET_SERVO, Set_Servo_Command),
    CONTENT(0x3C, MAV_CMD_DO_REPEAT_SERVO, Repeat_Servo_Command),
    P1(0x3D, MAV_CMD_DO_SET_ROI_NONE),
    CONTENT(0x3E, MAV_CMD_DO_DIGICAM_CONFIGURE, Digicam_Configure),
    CONTENT(0x3F, MAV_CMD_DO_DIGICAM_CONTROL, Digicam_Control),
    CONTENT(0x40, CMD_DO_MOUNT_CONTROL, Mount_Control),
    CONTENT(0x41, MAV_CMD_DO_SET_CAM_TRIGG_DIST, Cam_Trigg_Distance),
    P1(0x42, MAV_CMD_DO_FENCE_ENABLE),
    CONTENT(0x43, MAV_CMD_DO_AUX_FUNCTION, AuxFunction),
    P1(0x44, MAV_CMD_DO_PARACHUTE),
    P1(0x45, MAV_CMD_DO_INVERTED_FLIGHT),
    CONTENT(0x46, MAV_CMD_DO_GRIPPER, Gripper_Command),
    CONTENT_P1(0x47, MAV_CMD_DO_GUIDED_LIMITS, Guided_Limits_Command),
    P1(0x48, MAV_CMD_DO_AUTOTUNE_ENABLE),
    CONTENT(0x49, MAV_CMD_NAV_ALTITUDE_WAIT, Altitude_Wait),
    CONTENT(0x4A, MAV_CMD_DO_VTOL_TRANSITION, Do_VTOL_Transition),
    P1(0x4B, MAV_CMD_DO_SET_REVERSE),
    CONTENT(0x4C, MAV_CMD_DO_ENGINE_CONTROL, Do_Engine_Control),
    CONTENT(0x4D, MAV_CMD_NAV_SET_YAW_SPEED, Set_Yaw_Speed),
    CONTENT(0x4E, MAV_CMD_DO_WINCH, Winch_Command),
    P1(0x4F, MAV_CMD_DO_SET_RESUME_REPEAT_DIST),
    P1(0x50, MAV_CMD_DO_SPRAYER),
    CONTENT_P1(0x51, MAV_CMD_DO_SEND_SCRIPT_MESSAGE, scripting_Command),
    { 0x52, MAV_CMD_NAV_SCRIPT_TIME, Encoding::CONTENT, NAV_SCRIPT_TIME_SIZE },
    CONTENT(0x53, MAV_CMD_NAV_ATTITUDE_TIME, nav_attitude_time_Command),
    P1(0x54, MAV_CMD_DO_PAUSE_CONTINUE),
    CONTENT(0x55, MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, gimbal_manager_pitchyaw_Command),
    CONTENT(0x56, MAV_CMD_IMAGE_START_CAPTURE, image_start_capture_Command),
    P1(0x57, MAV_CMD_IMAGE_STOP_CAPTURE),
    CONTENT(0x58, MAV_CMD_SET_CAMERA_ZOOM, set_camera_zoom_Command),
    CONTENT(0x59, MAV_CMD_SET_CAMERA_FOCUS, set_camera_focus_Command),
    CONTENT(0x5A, MAV_CMD_SET_CAMERA_SOURCE, set_camera_source_Command),
    CONTENT(0x5B, MAV_CMD_VIDEO_START_CAPTURE, video_start_capture_Command),
    CONTENT(0x5C, MAV_CMD_VIDEO_STOP_CAPTURE, video_stop_capture_Command),
    { 0x5D, MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET, Encoding::CONTENT, ROI_WPNEXT_OFFSET_SIZE },
};

#undef CONTENT
#undef CONTENT_P1
#undef P1
#undef NONE
#undef LOCATION

// look up the table entry for an item code; nullptr if it is unknown
const AP_Mission_Codec::CodeInfo *AP_Mission_Codec::find_code(uint8_t code)
{
    for (const auto &info : codes) {
        if (info.code == code) {
            return &info;
        }
    }
    return nullptr;
}

// return the number of payload bytes used by a table entry
uint8_t AP_Mission_Codec::payload_size(const CodeInfo &info)
{
    switch (info.encoding) {
    case Encoding::NONE:
        return 0;
    case Encoding::P1:
        return 2;
    case Encoding::LOCATION:
        return sizeof(AP_Mission_PackedLocation);
    case Encoding::LOCATION_P1:
        return 2 + sizeof(AP_Mission_PackedLocation);
    case Encoding::CONTENT:
        return info.content_size;
    case Encoding::CONTENT_P1:
        return 2 + info.content_size;
    case Encoding::RAW:
        return 4 + info.content_size;
    }
    return 0;
}

// return the number of payload bytes used by an item code, or -1 if it
// is unknown
int16_t AP_Mission_Codec::payload_size(uint8_t code)
{
    const CodeInfo *info = find_code(code);
    if (info == nullptr) {
        return -1;
    }
    return payload_size(*info);
}

// pack a command's location, and the type-specific bits stored with it,
// into its stored form
void AP_Mission_Codec::pack_location(const AP_Mission::Mission_Command &cmd, AP_Mission_PackedLocation &packed)
{
    packed = {};
    // Location is not PACKED; field-wise copy it:
    packed.flags.relative_alt = cmd.content.location.relative_alt;
    packed.flags.loiter_ccw = cmd.content.location.loiter_ccw;
    packed.flags.terrain_alt = cmd.content.location.terrain_alt;
    packed.flags.origin_alt = cmd.content.location.origin_alt;
    packed.flags.loiter_xtrack = cmd.content.location.loiter_xtrack;
    packed.flags.type_specific_bit_0 = (cmd.type_specific_bits & (1U<<0)) >> 0;
    packed.flags.type_specific_bit_1 = (cmd.type_specific_bits & (1U<<1)) >> 1;
    packed.alt = cmd.content.location.alt;
    packed.lat = cmd.content.location.lat;
    packed.lng = cmd.content.location.lng;
}

// fill in a command's location and type-specific bits from their stored
// form
void AP_Mission_Codec::unpack_location(const AP_Mission_PackedLocation &packed, AP_Mission::Mission_Command &cmd)
{
    cmd.content.location.relative_alt = packed.flags.relative_alt;
    cmd.content.location.loiter_ccw = packed.flags.loiter_ccw;
    cmd.content.location.terrain_alt = packed.flags.terrain_alt;
    cmd.content.location.origin_alt = packed.flags.origin_alt;
    cmd.content.location.loiter_xtrack = packed.flags.loiter_xtrack;
    cmd.content.location.alt = packed.alt;
    cmd.content.location.lat = packed.lat;
    cmd.content.location.lng = packed.lng;
    if (packed.flags.type_specific_bit_0) {
        cmd.type_specific_bits |= 1U << 0;
    }
    if (packed.flags.type_specific_bit_1) {
        cmd.type_specific_bits |= 1U << 1;
    }
}

// choose the smallest code which stores cmd exactly, and fill in its
// payload. Returns false if cmd has a location and no code can store it
bool AP_Mission_Codec::encode(const AP_Mission::Mission_Command &cmd, uint8_t &code, uint8_t payload[MAX_PAYLOAD], uint8_t &len)
{
    // find the smallest code which stores cmd exactly
    const CodeInfo *best = nullptr;
    for (const auto &info : codes) {
        if (info.encoding == Encoding::RAW || info.command != cmd.id) {
            continue;
        }
        const bool has_p1 = (info.encoding == Encoding::P1 ||
                             info.encoding == Encoding::LOCATION_P1 ||
                             info.encoding == Encoding::CONTENT_P1);
        if (!has_p1 && cmd.p1 != 0) {
            continue;
        }
        if (best == nullptr || payload_size(info) < payload_size(*best)) {
            best = &info;
        }
    }

    if (best == nullptr) {
        // a location command can't use RAW: it has no room for one
        if (AP_Mission::stored_in_location(cmd.id)) {
            return false;
        }
        best = find_code(CODE_RAW);
    }

    code = best->code;
    len = payload_size(*best);
    memset(payload, 0, MAX_PAYLOAD);

    uint8_t *p = payload;
    switch (best->encoding) {
    case Encoding::RAW:
        memcpy(p, &cmd.id, 2);
        p += 2;
        FALLTHROUGH;
    case Encoding::P1:
    case Encoding::LOCATION_P1:
    case Encoding::CONTENT_P1:
        memcpy(p, &cmd.p1, 2);
        p += 2;
        break;
    case Encoding::NONE:
    case Encoding::LOCATION:
    case Encoding::CONTENT:
        break;
    }

    switch (best->encoding) {
    case Encoding::LOCATION:
    case Encoding::LOCATION_P1: {
        AP_Mission_PackedLocation packed;
        pack_location(cmd, packed);
        memcpy(p, &packed, sizeof(packed));
        break;
    }
    case Encoding::CONTENT:
    case Encoding::CONTENT_P1:
    case Encoding::RAW:
        // all options in Content other than location are packed
        memcpy(p, (const void *)&cmd.content, best->content_size);
        break;
    case Encoding::NONE:
    case Encoding::P1:
        break;
    }
    return true;
}

// rebuild a command from its code and payload. Returns false if the code
// is unknown or capacity is too small for it. cmd.index is left at 0
bool AP_Mission_Codec::decode(uint8_t code, const uint8_t *payload, uint8_t capacity, AP_Mission::Mission_Command &cmd)
{
    const CodeInfo *info = find_code(code);
    if (info == nullptr || payload_size(*info) > capacity) {
        return false;
    }

    cmd = {};
    cmd.id = info->command;

    const uint8_t *p = payload;
    switch (info->encoding) {
    case Encoding::RAW:
        memcpy(&cmd.id, p, 2);
        p += 2;
        FALLTHROUGH;
    case Encoding::P1:
    case Encoding::LOCATION_P1:
    case Encoding::CONTENT_P1:
        memcpy(&cmd.p1, p, 2);
        p += 2;
        break;
    case Encoding::NONE:
    case Encoding::LOCATION:
    case Encoding::CONTENT:
        break;
    }

    switch (info->encoding) {
    case Encoding::LOCATION:
    case Encoding::LOCATION_P1: {
        AP_Mission_PackedLocation packed;
        memcpy(&packed, p, sizeof(packed));
        unpack_location(packed, cmd);
        break;
    }
    case Encoding::CONTENT:
    case Encoding::CONTENT_P1:
    case Encoding::RAW:
        memcpy((void *)&cmd.content, p, info->content_size);
        break;
    case Encoding::NONE:
    case Encoding::P1:
        break;
    }
    return true;
}
