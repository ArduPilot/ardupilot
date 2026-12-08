/*
 * Aircraft Weathervane options common to vtol plane and copters
 */
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include "AC_WeatherVane.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_AHRS/AP_AHRS.h>

#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    #define WVANE_PARAM_ENABLED 1
    #define WVANE_PARAM_SPD_MAX_DEFAULT 0
    #define WVANE_PARAM_VELZ_MAX_DEFAULT 0
    #define WVANE_PARAM_GAIN_DEFAULT 0
#else
    #define WVANE_PARAM_ENABLED 0
    #define WVANE_PARAM_SPD_MAX_DEFAULT 2
    #define WVANE_PARAM_VELZ_MAX_DEFAULT 1
    #define WVANE_PARAM_GAIN_DEFAULT 1
#endif

// Cutoff frequency of the filter applied to the angle before the deadzone
#define WVANE_FILTER_CUTOFF_HZ 1.0

const AP_Param::GroupInfo AC_WeatherVane::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable
    // @Description: Enable weather vaning.  When active, the aircraft will automatically yaw into wind when in a VTOL position controlled mode. Pilot yaw commands override the weathervaning action.
    // @Values: -1:Only use during takeoffs or landing see weathervane takeoff and land override parameters,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind,5:Zero sideslip
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AC_WeatherVane, _direction, WVANE_PARAM_ENABLED, AP_PARAM_FLAG_ENABLE),

    // @Param: GAIN
    // @DisplayName: Weathervaning gain
    // @Description: This converts the target roll/pitch angle of the aircraft into the correcting (into wind) yaw rate. e.g. Gain = 2, roll = 30 deg, pitch = 0 deg, yaw rate = 60 deg/s.
    // @Range: 0.5 4
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("GAIN", 2, AC_WeatherVane, _gain, WVANE_PARAM_GAIN_DEFAULT),

    // @Param: ANG_MIN
    // @DisplayName: Weathervaning min angle
    // @Description: The minimum target roll/pitch angle before active weathervaning will start.  This provides a dead zone that is particularly useful for poorly trimmed quadplanes.
    // @Units: deg
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("ANG_MIN", 3, AC_WeatherVane, _min_dz_ang_deg, 1.0),

    // @Param: HGT_MIN
    // @DisplayName: Weathervaning min height
    // @Description: Above this height weathervaning is permitted.  If a range finder is fitted or if terrain is enabled, this parameter sets height AGL.  Otherwise, this parameter sets height above home.  Set zero to ignore minimum height requirement to activate weathervaning.
    // @Description{Plane}: Above this height weathervaning is permitted.  If RNGFND_LANDING is enabled or terrain is enabled then this parameter sets height AGL. Otherwise this parameter sets height above home.  Set zero to ignore minimum height requirement to activate weathervaning
    // @Units: m
    // @Range: 0 50
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("HGT_MIN", 4, AC_WeatherVane, _min_height, 0.0),

    // @Param: SPD_MAX
    // @DisplayName: Weathervaning max ground speed
    // @Description: Below this ground speed weathervaning is permitted. Set to 0 to ignore this condition when checking if vehicle should weathervane.
    // @Units: m/s
    // @Range: 0 50
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SPD_MAX", 5, AC_WeatherVane, _max_vel_xy, WVANE_PARAM_SPD_MAX_DEFAULT),

    // @Param: VELZ_MAX
    // @DisplayName: Weathervaning max vertical speed
    // @Description: The maximum climb or descent speed that the vehicle will still attempt to weathervane. Set to 0 to ignore this condition to get the aircraft to weathervane at any climb/descent rate.  This is particularly useful for aircraft with low disc loading that struggle with yaw control in decent.
    // @Units: m/s
    // @Range: 0 5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("VELZ_MAX", 6, AC_WeatherVane, _max_vel_z, WVANE_PARAM_VELZ_MAX_DEFAULT),

    // @Param: TAKEOFF
    // @DisplayName: Takeoff override
    // @Description: Override the weather vaning behaviour when in takeoffs
    // @Values: -1:No override,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind,5:Zero sideslip
    // @User: Standard
    AP_GROUPINFO("TAKEOFF", 7, AC_WeatherVane, _takeoff_direction, -1),

    // @Param: LAND
    // @DisplayName: Landing override
    // @Description: Override the weather vaning behaviour when in landing
    // @Values: -1:No override,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind,5:Zero sideslip
    // @User: Standard
    AP_GROUPINFO("LAND", 8, AC_WeatherVane, _landing_direction, -1),

    // @Param: OPTIONS
    // @DisplayName: Weathervaning options
    // @Description: Options impacting weathervaning behaviour
    // @Bitmask: 0:Use pitch when nose or tail-in for faster weathervaning
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 9, AC_WeatherVane, _options, 0),
    
    AP_GROUPEND
};


// Constructor
AC_WeatherVane::AC_WeatherVane(void)
{
    AP_Param::setup_object_defaults(this, var_info);
    angle_filter.set_cutoff_frequency(WVANE_FILTER_CUTOFF_HZ);
}

bool AC_WeatherVane::get_yaw_out(float &yaw_output, const int16_t pilot_yaw, const float hgt, const float roll_cdeg, const float pitch_cdeg, const bool is_takeoff, const bool is_landing)
{
    Direction dir = (Direction)_direction.get();
    if ((dir == Direction::OFF) || !allowed || (pilot_yaw != 0) || !is_positive(_gain)) {
        // parameter disabled, or 0 gain
        // disabled temporarily
        // dont't override pilot
        reset();
        return false;
    }

    // override direction when in takeoff for landing
    if (is_takeoff && (_takeoff_direction >= 0)) {
        dir = (Direction)_takeoff_direction.get();
    }
    if (is_landing && (_landing_direction >= 0)) {
        dir = (Direction)_landing_direction.get();
    }
    if (dir == Direction::OFF || (dir == Direction::TAKEOFF_OR_LAND_ONLY)) {
        // Disabled for takeoff or landing
        // Disabled if in flight and dir = -1
        reset();
        return false;
    }

    // Check if we are above the minimum height to weather vane
    if (is_positive(_min_height) && (hgt <= _min_height)) {
        reset();
        return false;
    }

    // Check if we meet the velocity thresholds to allow weathervaning
    if (is_positive(_max_vel_xy) || is_positive(_max_vel_z)) {
        Vector3f vel_ned;
        if (!AP::ahrs().get_velocity_NED(vel_ned) || // need speed estimate
                (is_positive(_max_vel_xy) && (vel_ned.xy().length_squared() > (_max_vel_xy*_max_vel_xy))) || // check xy speed
                (is_positive(_max_vel_z) && (fabsf(vel_ned.z) > _max_vel_z))) { // check z speed
            reset();
            return false;
        }
    }

    const uint64_t now_us = AP_HAL::micros64();
    const float dt = (now_us - last_check_us) * 1.0e-6;
    last_check_us = now_us;
    if (dt > 0.25) {
        // not run this function or reset recently
        reset();
        return false;
    }

    /*
      Use a 2 second buffer to ensure weathervaning occurs once the vehicle has
      clearly achieved an acceptable condition.
    */
    if (active_time_s < 2.0) {
        active_time_s += dt;
        return false;
    }

    const float deadzone_cdeg = _min_dz_ang_deg.get() * 100.0;

    // Signed angle before filtering and deadzone
    float angle_cdeg = 0.0;
    const char* dir_string = "";

    // should we enable pitch input for nose-in and tail-in?
    const bool pitch_enable = (_options & uint8_t(Options::PITCH_ENABLE)) != 0;

    switch (dir) {
        case Direction::OFF:
        case Direction::TAKEOFF_OR_LAND_ONLY:
            reset();
            return false;

        case Direction::NOSE_IN:
            angle_cdeg = fabsf(roll_cdeg);
            if (pitch_enable) {
                // Pitch has its own deadzone so a small pitch trim is ignored
                angle_cdeg += MAX(pitch_cdeg - deadzone_cdeg, 0.0);
            }
            if (is_negative(roll_cdeg)) {
                angle_cdeg *= -1.0;
            }
            dir_string = "nose in";
            break;

        case Direction::NOSE_OR_TAIL_IN:
            angle_cdeg = fabsf(roll_cdeg);
            if (is_negative(roll_cdeg) != is_positive(pitch_cdeg)) {
                angle_cdeg *= -1.0;
            }
            dir_string = "nose or tail in";
            break;

        case Direction::SIDE_IN:
            angle_cdeg = fabsf(pitch_cdeg);
            if (is_positive(pitch_cdeg) != is_positive(roll_cdeg)) {
                angle_cdeg *= -1.0;
            }
            dir_string = "side in";
            break;

        case Direction::TAIL_IN:
            angle_cdeg = fabsf(roll_cdeg);
            if (pitch_enable) {
                // Pitch has its own deadzone so a small pitch trim is ignored
                angle_cdeg += MAX(-pitch_cdeg - deadzone_cdeg, 0.0);
            }
            if (is_positive(roll_cdeg)) {
                angle_cdeg *= -1.0;
            }
            dir_string = "tail in";
            break;

        case Direction::ZERO_SIDESLIP: {
            // Thrust has no body Y component, so any measured body Y specific force
            // must be due to drag which we want to minimize
            // Earth frame accel is already corrected for bias and AHRS trim, rotate it back to the vehicle body frame
            const AP_AHRS &ahrs = AP::ahrs();
            const float accel_y = ahrs.earth_to_body(ahrs.get_accel_ef()).y;

            // Convert to the roll angle that would be needed to hold against the side force
            // This gives similar deadzone and gain behaviour to the existing methods
            // Wind from the right gives negative Y force and needs positive yaw
            angle_cdeg = rad_to_cd(safe_asin(-accel_y / GRAVITY_MSS));
            dir_string = "zero sideslip";
            break;
        }
    }

    if (active_msg_dir != dir) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Weathervane Active: %s", dir_string);
        (void)dir_string;  // in case GCS is disabled
        active_msg_dir = dir;
    }

    // Filter before the deadzone so noise on the input cannot dither through it
    const float filtered_angle_cdeg = angle_filter.apply(angle_cdeg, dt);

    // Apply deadzone, restore sign and apply gain
    float output = MAX(fabsf(filtered_angle_cdeg) - deadzone_cdeg, 0.0);
    if (is_negative(filtered_angle_cdeg)) {
        output *= -1.0;
    }
    yaw_output = output * _gain;
    return true;
}

// Reset the weathervane controller
void AC_WeatherVane::reset(void)
{
    angle_filter.reset(0.0);
    active_msg_dir = Direction::OFF;
    active_time_s = 0.0;
    last_check_us = AP_HAL::micros64();
}

