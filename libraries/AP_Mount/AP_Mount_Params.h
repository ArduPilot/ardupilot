#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <RC_Channel/RC_Channel_config.h>

class AP_Mount_Params {

public:

    static const struct AP_Param::GroupInfo var_info[];

    AP_Mount_Params(void);

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Mount_Params);

    // mount modes.  Values match MAV_MOUNT_MODE so MAVLink and
    // parameter values can be cast directly into this enumeration
    // (checked by static asserts in AP_Mount_Backend.cpp)
    enum class Mode : uint8_t {
        RETRACT = 0,
        NEUTRAL = 1,
        MAVLINK_TARGETING = 2,
#if AP_RC_CHANNEL_ENABLED
        RC_TARGETING = 3,
#endif  // AP_RC_CHANNEL_ENABLED
        GPS_POINT = 4,
        SYSID_TARGET = 5,
        HOME_LOCATION = 6,
        WPNEXT_OFFSET = 7,
    };

    AP_Int8     type;               // mount type (see Mount::Type enum)
    AP_Enum<Mode> default_mode;     // default mode on startup and when control is returned from autopilot
#if AP_RC_CHANNEL_ENABLED
    AP_Int16    rc_rate_max;        // Pilot rate control's maximum rate.  Set to zero to use angle control
#endif  // AP_RC_CHANNEL_ENABLED
    AP_Int16    roll_angle_min;     // roll angle min in degrees
    AP_Int16    roll_angle_max;     // roll angle max in degrees
    AP_Int16    pitch_angle_min;    // pitch angle min in degrees
    AP_Int16    pitch_angle_max;    // pitch angle max in degrees
    AP_Int16    yaw_angle_min;      // yaw angle min in degrees
    AP_Int16    yaw_angle_max;      // yaw angle max in degrees

    AP_Vector3f retract_angles;     // retracted position in degrees. vector.x = roll vector.y = pitch, vector.z=yaw
    AP_Vector3f neutral_angles;     // neutral position in degrees.  vector.x = roll vector.y = pitch, vector.z=yaw

    AP_Float    roll_stb_lead;      // roll lead control gain (only used by servo backend)
    AP_Float    pitch_stb_lead;     // pitch lead control gain (only used by servo backend)
    AP_UInt32  sysid_default;      // target sysid for mount to follow
    AP_UInt32   dev_id;             // Device id taking into account bus
    AP_UInt8    options;            // mount options bitmask
    AP_Int8     attitude_rate_hz;    // MAVLink vehicle attitude rate sent to gimbal
    AP_Int8     target_rate_hz;      // MAVLink target rate sent to gimbal
};
