/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  Plane-specific OSD parameter metadata registration
 */

#include <AP_OSD/AP_OSD_config.h>

#if OSD_PARAM_ENABLED

#include <AP_OSD/AP_OSD.h>

#include <SRV_Channel/SRV_Channel.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Notify/AP_Notify_config.h>
#include <AP_LandingGear/AP_LandingGear_config.h>
#include <AP_ICEngine/AP_ICEngine_config.h>
#include <AP_Generator/AP_Generator_config.h>

#include "Plane.h"

static const AP_OSD_ParamSetting::ParamMetadata::NamedValue servo_names[] {
    { SRV_Channel::k_none, "NONE" },
    { SRV_Channel::k_manual, "RCPASS" },
    { SRV_Channel::k_flap, "FLAP" },
    { SRV_Channel::k_flap_auto, "FLAP_AUTO" },
    { SRV_Channel::k_aileron, "AIL" },
#if HAL_MOUNT_ENABLED
    { SRV_Channel::k_mount_pan, "MNT_PAN" },
    { SRV_Channel::k_mount_tilt, "MNT_TLT" },
    { SRV_Channel::k_mount_roll, "MNT_RLL" },
    { SRV_Channel::k_mount_open, "MNT_OPEN" },
#endif
#if AP_CAMERA_ENABLED
    { SRV_Channel::k_cam_trigger, "CAM_TRG" },
#endif
#if HAL_MOUNT_ENABLED
    { SRV_Channel::k_mount2_pan, "MNT2_PAN" },
    { SRV_Channel::k_mount2_tilt, "MNT2_TLT" },
    { SRV_Channel::k_mount2_roll, "MNT2_RLL" },
    { SRV_Channel::k_mount2_open, "MNT2_OPEN" },
#endif
    { SRV_Channel::k_dspoilerLeft1, "DIF_SPL_L1" },
    { SRV_Channel::k_dspoilerRight1, "DIF_SPL_R1" },
    { SRV_Channel::k_elevator, "ELE" },
    { SRV_Channel::k_rudder, "RUD" },
#if HAL_SPRAYER_ENABLED
    { SRV_Channel::k_sprayer_pump, "SPR_PMP" },
    { SRV_Channel::k_sprayer_spinner, "SPR_SPIN" },
#endif
    { SRV_Channel::k_flaperon_left, "FLPRON_L" },
    { SRV_Channel::k_flaperon_right, "FLPRON_R" },
    { SRV_Channel::k_steering, "GRND_STEER" },
#if HAL_PARACHUTE_ENABLED
    { SRV_Channel::k_parachute_release, "PARACHT" },
#endif
#if AP_GRIPPER_ENABLED
    { SRV_Channel::k_gripper, "GRIP" },
#endif
#if AP_LANDINGGEAR_ENABLED
    { SRV_Channel::k_landing_gear_control, "GEAR" },
#endif
#if AP_ICENGINE_ENABLED
    { SRV_Channel::k_engine_run_enable, "ENG_RUN_EN" },
#endif
    { SRV_Channel::k_motor_tilt, "MOT_TLT" },
#if HAL_GENERATOR_ENABLED
    { SRV_Channel::k_generator_control, "GEN_CTRL" },
#endif
    { SRV_Channel::k_tiltMotorRear, "TLTMOT_REAR" },
    { SRV_Channel::k_tiltMotorRearLeft, "TLTMOT_RL" },
    { SRV_Channel::k_tiltMotorRearRight, "TLTMOT_RR" },
#if AP_ICENGINE_ENABLED
    { SRV_Channel::k_ignition, "IGN" },
    { SRV_Channel::k_starter, "START" },
#endif
    { SRV_Channel::k_throttle, "THR" },
    { SRV_Channel::k_throttleLeft, "THR_L" },
    { SRV_Channel::k_throttleRight, "THR_R" },
    { SRV_Channel::k_tiltMotorLeft, "TLTMOT_L" },
    { SRV_Channel::k_tiltMotorRight, "TLTMOT_R" },
    { SRV_Channel::k_elevon_left, "ELEVN_L" },
    { SRV_Channel::k_elevon_right, "ELEVN_R" },
    { SRV_Channel::k_vtail_left, "VTAIL_L" },
    { SRV_Channel::k_vtail_right, "VTAIL_R" },
    { SRV_Channel::k_boost_throttle, "BOOST_THR" },
    { SRV_Channel::k_dspoilerLeft2, "DIF_SPL_L2" },
    { SRV_Channel::k_dspoilerRight2, "DIF_SPL_R2" },
#if AP_CAMERA_ENABLED
    { SRV_Channel::k_cam_iso, "CAM_ISO" },
    { SRV_Channel::k_cam_aperture, "CAM_APTR" },
    { SRV_Channel::k_cam_focus, "CAM_FOC" },
    { SRV_Channel::k_cam_shutter_speed, "CAM_SH_SPD" },
#endif
    { SRV_Channel::k_airbrake, "AIRBRAKE" },
    { SRV_Channel::k_roll_out, "RAT_RLL" },
    { SRV_Channel::k_pitch_out, "RAT_PIT" },
    { SRV_Channel::k_thrust_out, "RAT_THRST" },
    { SRV_Channel::k_yaw_out, "RAT_YAW" },
#if AP_NOTIFY_PROFILED_ENABLED
    { SRV_Channel::k_ProfiLED_Clock, "PRLED_CLK" },
#endif
    { SRV_Channel::k_min, "MIN" },
    { SRV_Channel::k_trim, "TRIM" },
    { SRV_Channel::k_max, "MAX" },
    { SRV_Channel::k_alarm, "ALARM" },
    { SRV_Channel::k_alarm_inverted, "ALARM_INV" },
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    { SRV_Channel::k_lift_release, "LIFT_REL" },
#endif
#if AP_CAMERA_ENABLED
    { SRV_Channel::k_cam_zoom, "CAM_ZOOM" },
#endif
};
static const AP_OSD_ParamSetting::ParamMetadata::NumberedName servo_numbered_names[] {
    { SRV_Channel::k_motor1, SRV_Channel::k_motor8, 1, "MOT_%u" },
    { SRV_Channel::k_rcin1, SRV_Channel::k_rcin16, 1, "RCIN_%u" },
    { SRV_Channel::k_motor9, SRV_Channel::k_motor12, 9, "MOT_%u" },
#if AP_EXTERNAL_BINDING_ENABLED
    { SRV_Channel::k_scripting1, SRV_Channel::k_scripting16, 1, "SCRPT_%u" },
#endif
#if AP_NOTIFY_NEOPIXEL_ENABLED
    { SRV_Channel::k_LED_neopixel1, SRV_Channel::k_LED_neopixel4, 1, "NEOPX_%u" },
#endif
#if AP_NOTIFY_PROFILED_ENABLED
    { SRV_Channel::k_ProfiLED_1, SRV_Channel::k_ProfiLED_3, 1, "PRLED_%u" },
#endif
    { SRV_Channel::k_rcin1_mapped, SRV_Channel::k_rcin16_mapped, 1, "RCIN%u_SCL" },
    { SRV_Channel::k_motor13, SRV_Channel::k_motor32, 13, "MOT_%u" },
};

struct PlaneServoFunctionMeta : AP_OSD_ParamSetting::ParamMetadata {
    constexpr PlaneServoFunctionMeta() : AP_OSD_ParamSetting::ParamMetadata(0, SRV_Channel::k_cam_zoom, 1) {}
    const char *name_for_value(uint8_t v, char *buf, uint8_t buflen) const override {
        return name_from_tables(servo_names, ARRAY_SIZE(servo_names),
                                servo_numbered_names, ARRAY_SIZE(servo_numbered_names), v, buf, buflen);
    }
};
static const PlaneServoFunctionMeta meta_servo_function;

struct PlaneFlightModesMeta : AP_OSD_ParamSetting::ParamMetadata {
    constexpr PlaneFlightModesMeta() : AP_OSD_ParamSetting::ParamMetadata(0, 27, 1) {}
    const char *name_for_value(uint8_t v, char *buf, uint8_t buflen) const override {
        switch (Mode::Number(v)) {
        case Mode::Number::MANUAL:        return "MAN";
        case Mode::Number::CIRCLE:        return "CIRC";
        case Mode::Number::STABILIZE:     return "STAB";
        case Mode::Number::TRAINING:      return "TRAIN";
        case Mode::Number::ACRO:          return "ACRO";
        case Mode::Number::FLY_BY_WIRE_A: return "FBWA";
        case Mode::Number::FLY_BY_WIRE_B: return "FBWB";
        case Mode::Number::CRUISE:        return "CRUISE";
        case Mode::Number::AUTOTUNE:      return "ATUNE";
        case Mode::Number::AUTO:          return "AUTO";
        case Mode::Number::RTL:           return "RTL";
        case Mode::Number::LOITER:        return "LOIT";
        case Mode::Number::TAKEOFF:       return "TKOF";
        case Mode::Number::AVOID_ADSB:    return "ADSB";
        case Mode::Number::GUIDED:        return "GUID";
#if HAL_QUADPLANE_ENABLED
        case Mode::Number::QSTABILIZE:    return "QSTAB";
        case Mode::Number::QHOVER:        return "QHOV";
        case Mode::Number::QLOITER:       return "QLOIT";
        case Mode::Number::QLAND:         return "QLAND";
        case Mode::Number::QRTL:          return "QRTL";
#if QAUTOTUNE_ENABLED
        case Mode::Number::QAUTOTUNE:     return "QTUNE";
#endif
        case Mode::Number::QACRO:         return "QACRO";
#endif
        case Mode::Number::THERMAL:       return "THRML";
#if HAL_QUADPLANE_ENABLED
        case Mode::Number::LOITER_ALT_QLAND: return "L2QLND";
#endif
#if MODE_AUTOLAND_ENABLED
        case Mode::Number::AUTOLAND:      return "AUTOLND";
#endif
        case Mode::Number::GLIDE:         return "GLIDE";
        default: return nullptr;
        }
    }
};
static const PlaneFlightModesMeta meta_flt_modes;

struct PlaneFailsafeActionMeta : AP_OSD_ParamSetting::ParamMetadata {
    constexpr PlaneFailsafeActionMeta() : AP_OSD_ParamSetting::ParamMetadata(0, 7, 1) {}
    const char *name_for_value(uint8_t v, char *buf, uint8_t buflen) const override {
        switch ((Plane::Failsafe_Action)v) {
        case Plane::Failsafe_Action_None:           return "NONE";
        case Plane::Failsafe_Action_RTL:            return "RTL";
        case Plane::Failsafe_Action_Land:           return "LAND";
        case Plane::Failsafe_Action_Terminate:      return "TERM";
#if HAL_QUADPLANE_ENABLED
        case Plane::Failsafe_Action_QLand:          return "QLAND";
        case Plane::Failsafe_Action_Loiter_alt_QLand: return "LOIT_QLAND";
#endif
        case Plane::Failsafe_Action_Parachute:      return "PARA";
        case Plane::Failsafe_Action_AUTOLAND_OR_RTL: return "ALND_RTL";
        }
        return nullptr;
    }
};
static const PlaneFailsafeActionMeta meta_fs_act;

struct PlaneShortFailsafeMeta : AP_OSD_ParamSetting::ParamMetadata {
    constexpr PlaneShortFailsafeMeta() : AP_OSD_ParamSetting::ParamMetadata(0, 4, 1) {}
    const char *name_for_value(uint8_t v, char *buf, uint8_t buflen) const override {
        switch ((failsafe_action_short)v) {
        case FS_ACTION_SHORT_BESTGUESS: return "CRC_NOCHNGE";
        case FS_ACTION_SHORT_CIRCLE:    return "CIRC";
        case FS_ACTION_SHORT_GLIDE:     return "GLIDE";
        case FS_ACTION_SHORT_DISABLED:  return "DSABLE";
        case FS_ACTION_SHORT_FBWB:      return "FBWB";
        }
        return nullptr;
    }
};
static const PlaneShortFailsafeMeta meta_fs_shrt;

struct PlaneLongFailsafeMeta : AP_OSD_ParamSetting::ParamMetadata {
    constexpr PlaneLongFailsafeMeta() : AP_OSD_ParamSetting::ParamMetadata(0, 5, 1) {}
    const char *name_for_value(uint8_t v, char *buf, uint8_t buflen) const override {
        switch ((failsafe_action_long)v) {
        case FS_ACTION_LONG_CONTINUE:   return "CNTNUE";
        case FS_ACTION_LONG_RTL:        return "RTL";
        case FS_ACTION_LONG_GLIDE:      return "GLIDE";
        case FS_ACTION_LONG_PARACHUTE:  return "PARACHT";
        case FS_ACTION_LONG_AUTO:       return "AUTO";
        case FS_ACTION_LONG_AUTOLAND:   return "AUTOLND";
        }
        return nullptr;
    }
};
static const PlaneLongFailsafeMeta meta_fs_lng;

const AP_OSD_ParamSetting::VehicleMetadata AP_OSD_ParamSetting::vehicle_metadata {
    meta_servo_function,    // SERVO_FUNCTION
    meta_flt_modes,         // FLIGHT_MODE
    meta_fs_act,            // FAILSAFE_ACTION
    meta_fs_shrt,           // FAILSAFE_ACTION_1
    meta_fs_lng,            // FAILSAFE_ACTION_2
};

#endif  // OSD_PARAM_ENABLED
