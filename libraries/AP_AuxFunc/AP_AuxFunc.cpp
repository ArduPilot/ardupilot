/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 *       AP_AuxFunc.cpp - auxiliary functions, triggered by RC switches,
 *       buttons, MAVLink, missions and scripting
 */

#include "AP_AuxFunc_config.h"

#if AP_AUXFUNC_ENABLED

#include "AP_AuxFunc.h"

#include <AP_HAL/AP_HAL.h>
extern const AP_HAL::HAL& hal;

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>
#include <AC_Avoidance/AC_Avoid.h>
#include <AC_Sprayer/AC_Sprayer.h>
#include <AP_Camera/AP_Camera.h>
#include <AP_Camera/AP_RunCam.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_Generator/AP_Generator.h>
#include <AP_Gripper/AP_Gripper.h>
#include <AP_GyroFFT/AP_GyroFFT.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_ADSB/AP_ADSB.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_LandingGear/AP_LandingGear.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_ServoRelayEvents/AP_ServoRelayEvents.h>
#include <SRV_Channel/SRV_Channel.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_Avoidance/AP_Avoidance.h>
#include <AP_GPS/AP_GPS.h>
#include <AC_Fence/AC_Fence.h>
#include <AP_OpticalFlow/AP_OpticalFlow.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Mount/AP_Mount.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_VideoTX/AP_VideoTX.h>
#include <AP_Torqeedo/AP_Torqeedo.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Parachute/AP_Parachute_config.h>
#include <AP_Scripting/AP_Scripting.h>

AP_AuxFunc *AP_AuxFunc::_singleton;

AP_AuxFunc::AP_AuxFunc()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_AuxFunc must be singleton");
    }
#endif
    _singleton = this;
}

// init_aux_switch_function - initialize aux functions
void AP_AuxFunc::init_function(const Function ch_option, const SwitchPos ch_flag, const uint16_t source_index)
{
    // init channel options
    switch (ch_option) {
    // the following functions do not need to be initialised:
#if AP_ARMING_ENABLED
    case Function::ARMDISARM:
    case Function::ARMDISARM_AIRMODE:
#endif
#if AP_BATTERY_ENABLED
    case Function::BATTERY_MPPT_ENABLE:
#endif
#if AP_CAMERA_ENABLED
    case Function::CAMERA_TRIGGER:
#endif
#if AP_MISSION_ENABLED
    case Function::CLEAR_WP:
#endif
    case Function::COMPASS_LEARN:
#if AP_ARMING_ENABLED
    case Function::DISARM:
#endif
    case Function::DO_NOTHING:
#if AP_GRIPPER_ENABLED
    case Function::GRIPPER:
#endif
#if AP_LANDINGGEAR_ENABLED
    case Function::LANDING_GEAR:
#endif
    case Function::LOST_VEHICLE_SOUND:
#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
    case Function::RELAY:
    case Function::RELAY2:
    case Function::RELAY3:
    case Function::RELAY4:
    case Function::RELAY5:
    case Function::RELAY6:
#endif
#if HAL_VISUALODOM_ENABLED
    case Function::VISODOM_ALIGN:
#endif
#if AP_AHRS_ENABLED
    case Function::EKF_LANE_SWITCH:
    case Function::EKF_YAW_RESET:
#endif
#if AP_AHRS_EKF_RESET_ENABLED
    case Function::EKF_RESET:
#endif
#if HAL_GENERATOR_ENABLED
    case Function::GENERATOR: // don't turn generator on or off initially
#endif
#if AP_AHRS_ENABLED
    case Function::EKF_SOURCE_SET:
#endif
#if HAL_TORQEEDO_ENABLED
    case Function::TORQEEDO_CLEAR_ERR:
#endif
#if AP_EXTERNAL_BINDING_ENABLED
    case Function::SCRIPTING_1:
    case Function::SCRIPTING_2:
    case Function::SCRIPTING_3:
    case Function::SCRIPTING_4:
    case Function::SCRIPTING_5:
    case Function::SCRIPTING_6:
    case Function::SCRIPTING_7:
    case Function::SCRIPTING_8:
    case Function::SCRIPTING_9:
    case Function::SCRIPTING_10:
    case Function::SCRIPTING_11:
    case Function::SCRIPTING_12:
    case Function::SCRIPTING_13:
    case Function::SCRIPTING_14:
    case Function::SCRIPTING_15:
    case Function::SCRIPTING_16:
    case Function::STOP_RESTART_SCRIPTING:
#endif
#if AP_VIDEOTX_ENABLED
    case Function::VTX_POWER:
#endif
#if AP_OPTICALFLOW_CALIBRATOR_ENABLED
    case Function::OPTFLOW_CAL:
#endif
    case Function::TURBINE_START:
#if HAL_MOUNT_ENABLED
    case Function::MOUNT1_ROLL:
    case Function::MOUNT1_PITCH:
    case Function::MOUNT1_YAW:
    case Function::MOUNT2_ROLL:
    case Function::MOUNT2_PITCH:
    case Function::MOUNT2_YAW:
#endif
#if HAL_GENERATOR_ENABLED
    case Function::LOWEHEISER_STARTER:
#endif
#if COMPASS_CAL_ENABLED
    case Function::MAG_CAL:
#endif
#if AP_CAMERA_ENABLED
    case Function::CAMERA_IMAGE_TRACKING:
#endif
#if HAL_MOUNT_ENABLED
    case Function::MOUNT_LRF_ENABLE:
#endif
#if HAL_GENERATOR_ENABLED
    case Function::LOWEHEISER_THROTTLE:
#endif
        break;

    // these functions require explicit initialization
#if HAL_ADSB_ENABLED
    case Function::AVOID_ADSB:
#endif
    case Function::AVOID_PROXIMITY:
#if AP_FENCE_ENABLED
    case Function::FENCE:
#endif
#if AP_GPS_ENABLED
    case Function::GPS_DISABLE:
    case Function::GPS_DISABLE_YAW:
#endif
#if AP_INERTIALSENSOR_KILL_IMU_ENABLED
    case Function::KILL_IMU1:
    case Function::KILL_IMU2:
    case Function::KILL_IMU3:
#endif
#if AP_MISSION_ENABLED
    case Function::MISSION_RESET:
#endif
    case Function::MOTOR_ESTOP:
    case Function::RC_OVERRIDE_ENABLE:
#if AP_CAMERA_RUNCAM_ENABLED
    case Function::RUNCAM_CONTROL:
    case Function::RUNCAM_OSD_CONTROL:
#endif
#if HAL_SPRAYER_ENABLED
    case Function::SPRAYER:
#endif
#if AP_AIRSPEED_ENABLED
    case Function::DISABLE_AIRSPEED_USE:
#endif
    case Function::FFT_NOTCH_TUNE:
#if HAL_MOUNT_ENABLED
    case Function::RETRACT_MOUNT1:
    case Function::RETRACT_MOUNT2:
    case Function::MOUNT_YAW_LOCK:
    case Function::MOUNT_RP_LOCK:
#if AP_MOUNT_POI_LOCK_ENABLED
    case Function::MOUNT_POI_LOCK:
#endif //AP_MOUNT_POI_LOCK_ENABLED
#endif //HAL_MOUNT_ENABLED
#if HAL_LOGGING_ENABLED
    case Function::LOG_PAUSE:
#endif
    case Function::ARM_EMERGENCY_STOP:
#if AP_CAMERA_ENABLED
    case Function::CAMERA_REC_VIDEO:
    case Function::CAMERA_ZOOM:
    case Function::CAMERA_MANUAL_FOCUS:
    case Function::CAMERA_AUTO_FOCUS:
    case Function::CAMERA_LENS:
#endif
#if AP_AHRS_ENABLED
    case Function::AHRS_TYPE:
#endif
        run_function(ch_option, ch_flag, Trigger::Source::INIT, source_index);
        break;
    default:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Failed to init: RC%u_OPTION: %u",
                        (unsigned)(source_index+1), (unsigned)ch_option);
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_BoardConfig::config_error("Failed to init: RC%u_OPTION: %u",
                                     (unsigned)(source_index+1), (unsigned)ch_option);
#endif
        break;
    }
}

#if AP_AUXFUNC_STRINGS_ENABLED

const AP_AuxFunc::LookupTable AP_AuxFunc::lookuptable[] = {
#if AP_MISSION_ENABLED
    { Function::SAVE_WP,"SaveWaypoint"},
#endif
#if AP_CAMERA_ENABLED
    { Function::CAMERA_TRIGGER,"CameraTrigger"},
#endif
#if AP_RANGEFINDER_ENABLED
    { Function::RANGEFINDER,"Rangefinder"},
#endif
#if AP_FENCE_ENABLED
    { Function::FENCE,"Fence"},
#endif
#if HAL_SPRAYER_ENABLED
    { Function::SPRAYER,"Sprayer"},
#endif
#if HAL_PARACHUTE_ENABLED
    { Function::PARACHUTE_ENABLE,"ParachuteEnable"},
    { Function::PARACHUTE_RELEASE,"ParachuteRelease"},
    { Function::PARACHUTE_3POS,"Parachute3Position"},
#endif
#if AP_MISSION_ENABLED
    { Function::MISSION_RESET,"MissionReset"},
#endif
#if HAL_MOUNT_ENABLED
    { Function::RETRACT_MOUNT1,"RetractMount1"},
    { Function::RETRACT_MOUNT2,"RetractMount2"},
#endif
#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
    { Function::RELAY,"Relay1"},
#endif
    { Function::MOTOR_ESTOP,"MotorEStop"},
    { Function::MOTOR_INTERLOCK,"MotorInterlock"},
#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
    { Function::RELAY2,"Relay2"},
    { Function::RELAY3,"Relay3"},
    { Function::RELAY4,"Relay4"},
#endif
    { Function::PRECISION_LOITER,"PrecisionLoiter"},
    { Function::AVOID_PROXIMITY,"AvoidProximity"},
#if AP_WINCH_ENABLED
    { Function::WINCH_ENABLE,"WinchEnable"},
    { Function::WINCH_CONTROL,"WinchControl"},
#endif
#if AP_MISSION_ENABLED
    { Function::CLEAR_WP,"ClearWaypoint"},
#endif
    { Function::COMPASS_LEARN,"CompassLearn"},
    { Function::SAILBOAT_TACK,"SailboatTack"},
#if AP_GPS_ENABLED
    { Function::GPS_DISABLE,"GPSDisable"},
    { Function::GPS_DISABLE_YAW,"GPSDisableYaw"},
#endif
#if AP_AIRSPEED_ENABLED
    { Function::DISABLE_AIRSPEED_USE,"DisableAirspeedUse"},
#endif
#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
    { Function::RELAY5,"Relay5"},
    { Function::RELAY6,"Relay6"},
#endif
    { Function::SAILBOAT_MOTOR_3POS,"SailboatMotor"},
    { Function::SURFACE_TRACKING,"SurfaceTracking"},
#if AP_CAMERA_RUNCAM_ENABLED
    { Function::RUNCAM_CONTROL,"RunCamControl"},
    { Function::RUNCAM_OSD_CONTROL,"RunCamOSDControl"},
#endif
#if HAL_VISUALODOM_ENABLED
    { Function::VISODOM_ALIGN,"VisOdomAlign"},
#endif
    { Function::AIRMODE, "AirMode"},
#if AP_CAMERA_ENABLED
    { Function::CAM_MODE_TOGGLE,"CamModeToggle"},
#endif
#if HAL_GENERATOR_ENABLED
    { Function::GENERATOR,"Generator"},
#endif
#if AP_BATTERY_ENABLED
    { Function::BATTERY_MPPT_ENABLE,"Battery MPPT Enable"},
#endif
#if AP_AIRSPEED_AUTOCAL_ENABLE
    { Function::ARSPD_CALIBRATE,"Calibrate Airspeed"},
#endif
#if HAL_TORQEEDO_ENABLED
    { Function::TORQEEDO_CLEAR_ERR, "Torqeedo Clear Err"},
#endif
    { Function::EMERGENCY_LANDING_EN, "Emergency Landing"},
    { Function::WEATHER_VANE_ENABLE, "Weathervane"},
    { Function::TURBINE_START, "Turbine Start"},
    { Function::FFT_NOTCH_TUNE, "FFT Notch Tuning"},
#if HAL_MOUNT_ENABLED
    { Function::MOUNT_YAW_LOCK, "Mount Yaw Lock"},
    { Function::MOUNT_RP_LOCK, "Mount Roll/Pitch Lock"},
#endif //HAL_MOUNT_ENABLED
#if HAL_LOGGING_ENABLED
    { Function::LOG_PAUSE, "Pause Stream Logging"},
#endif
#if AP_CAMERA_ENABLED
    { Function::CAMERA_REC_VIDEO, "Camera Record Video"},
    { Function::CAMERA_ZOOM, "Camera Zoom"},
    { Function::CAMERA_MANUAL_FOCUS, "Camera Manual Focus"},
    { Function::CAMERA_AUTO_FOCUS, "Camera Auto Focus"},
    { Function::CAMERA_IMAGE_TRACKING, "Camera Image Tracking"},
    { Function::CAMERA_LENS, "Camera Lens"},
#endif
#if HAL_MOUNT_ENABLED
    { Function::MOUNT_LRF_ENABLE, "Mount LRF Enable"},
#endif
};

/* lookup the announcement for switch change */
const char *AP_AuxFunc::string_for_function(Function function)
{
    for (const struct LookupTable &entry : lookuptable) {
        if (entry.option == function) {
            return entry.announcement;
        }
    }
    return nullptr;
}

/* find string for position */
const char *AP_AuxFunc::string_for_pos(SwitchPos pos)
{
    switch (pos) {
    case SwitchPos::HIGH:
        return "HIGH";
    case SwitchPos::MIDDLE:
        return "MIDDLE";
    case SwitchPos::LOW:
        return "LOW";
    }
    return "";
}

#endif // AP_AUXFUNC_STRINGS_ENABLED

void AP_AuxFunc::do_function_armdisarm(const SwitchPos ch_flag)
{
    // arm or disarm the vehicle
    switch (ch_flag) {
    case SwitchPos::HIGH:
        AP::arming().arm(AP_Arming::Method::AUXSWITCH, true);
        break;
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::LOW:
        AP::arming().disarm(AP_Arming::Method::AUXSWITCH);
        break;
    }
}

#if AP_ADSB_AVOIDANCE_ENABLED
void AP_AuxFunc::do_function_avoid_adsb(const SwitchPos ch_flag)
{
    AP_Avoidance *avoidance = AP::ap_avoidance();
    if (avoidance == nullptr) {
        return;
    }
    if (ch_flag == SwitchPos::HIGH) {
        AP_ADSB *adsb = AP::ADSB();
        if (adsb == nullptr) {
            return;
        }
        // try to enable AP_Avoidance
        if (!adsb->enabled() || !adsb->healthy()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ADSB not available");
            return;
        }
        avoidance->enable();
        LOGGER_WRITE_EVENT(LogEvent::AVOIDANCE_ADSB_ENABLE);
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ADSB Avoidance Enabled");
        return;
    }

    // disable AP_Avoidance
    avoidance->disable();
    LOGGER_WRITE_EVENT(LogEvent::AVOIDANCE_ADSB_DISABLE);
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "ADSB Avoidance Disabled");
}
#endif  // AP_ADSB_AVOIDANCE_ENABLED

void AP_AuxFunc::do_function_avoid_proximity(const SwitchPos ch_flag)
{
#if AP_AVOIDANCE_ENABLED && !APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    AC_Avoid *avoid = AP::ac_avoid();
    if (avoid == nullptr) {
        return;
    }

    switch (ch_flag) {
    case SwitchPos::HIGH:
        avoid->proximity_avoidance_enable(true);
        break;
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::LOW:
        avoid->proximity_avoidance_enable(false);
        break;
    }
#endif // !APM_BUILD_ArduPlane
}

#if AP_CAMERA_ENABLED
void AP_AuxFunc::do_function_camera_trigger(const SwitchPos ch_flag)
{
    if (ch_flag == SwitchPos::HIGH) {
        AP_Camera *camera = AP::camera();
        if (camera == nullptr) {
            return;
        }
        camera->take_picture();
    }
}

bool AP_AuxFunc::do_function_record_video(const SwitchPos ch_flag)
{
    AP_Camera *camera = AP::camera();
    if (camera == nullptr) {
        return false;
    }
    return camera->record_video(ch_flag == SwitchPos::HIGH);
}

bool AP_AuxFunc::do_function_camera_zoom(const SwitchPos ch_flag)
{
    AP_Camera *camera = AP::camera();
    if (camera == nullptr) {
        return false;
    }
    int8_t zoom_step = 0;   // zoom out = -1, hold = 0, zoom in = 1
    switch (ch_flag) {
    case SwitchPos::HIGH:
        zoom_step = 1;  // zoom in
        break;
    case SwitchPos::MIDDLE:
        zoom_step = 0;  // zoom hold
        break;
    case SwitchPos::LOW:
        zoom_step = -1; // zoom out
        break;
    }
    return camera->set_zoom(ZoomType::RATE, zoom_step);
}

bool AP_AuxFunc::do_function_camera_manual_focus(const SwitchPos ch_flag)
{
    AP_Camera *camera = AP::camera();
    if (camera == nullptr) {
        return false;
    }
    int8_t focus_step = 0;  // focus in = -1, focus hold = 0, focus out = 1
    switch (ch_flag) {
    case SwitchPos::HIGH:
        // wide shot, focus out
        focus_step = 1;
        break;
    case SwitchPos::MIDDLE:
        focus_step = 0;
        break;
    case SwitchPos::LOW:
        // close shot, focus in
        focus_step = -1;
        break;
    }
    return camera->set_focus(FocusType::RATE, focus_step) == SetFocusResult::ACCEPTED;
}

bool AP_AuxFunc::do_function_camera_auto_focus(const SwitchPos ch_flag)
{
    if (ch_flag == SwitchPos::HIGH) {
        AP_Camera *camera = AP::camera();
        if (camera == nullptr) {
            return false;
        }
        return camera->set_focus(FocusType::AUTO, 0) == SetFocusResult::ACCEPTED;
    }
    return false;
}

bool AP_AuxFunc::do_function_camera_image_tracking(const SwitchPos ch_flag)
{
    AP_Camera *camera = AP::camera();
    if (camera == nullptr) {
        return false;
    }
    // High position enables tracking a POINT in middle of image
    // Low or Mediums disables tracking.  (0.5,0.5) is still passed in but ignored
    return camera->set_tracking(ch_flag == SwitchPos::HIGH ? TrackingType::TRK_POINT : TrackingType::TRK_NONE, Vector2f{0.5, 0.5}, Vector2f{});
}

bool AP_AuxFunc::do_function_camera_lens(const SwitchPos ch_flag)
{
#if AP_CAMERA_SET_CAMERA_SOURCE_ENABLED
    AP_Camera *camera = AP::camera();
    if (camera == nullptr) {
        return false;
    }
    // Low selects lens 0 (default), Mediums selects lens1, High selects lens2
    return camera->set_lens((uint8_t)ch_flag);
#else
    return false;
#endif // AP_CAMERA_SET_CAMERA_SOURCE_ENABLED
}
#endif // AP_CAMERA_ENABLED

#if AP_CAMERA_RUNCAM_ENABLED
void AP_AuxFunc::do_function_runcam_control(const SwitchPos ch_flag)
{
    AP_RunCam *runcam = AP::runcam();
    if (runcam == nullptr) {
        return;
    }

    switch (ch_flag) {
    case SwitchPos::HIGH:
        runcam->start_recording();
        break;
    case SwitchPos::MIDDLE:
        runcam->osd_option();
        break;
    case SwitchPos::LOW:
        runcam->stop_recording();
        break;
    }
}

void AP_AuxFunc::do_function_runcam_osd_control(const SwitchPos ch_flag)
{
    AP_RunCam *runcam = AP::runcam();
    if (runcam == nullptr) {
        return;
    }

    switch (ch_flag) {
    case SwitchPos::HIGH:
        runcam->enter_osd();
        break;
    case SwitchPos::MIDDLE:
    case SwitchPos::LOW:
        runcam->exit_osd();
        break;
    }
}
#endif

#if AP_FENCE_ENABLED
// enable or disable the fence
void AP_AuxFunc::do_function_fence(const SwitchPos ch_flag)
{
    AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        return;
    }

    fence->enable_configured(ch_flag == SwitchPos::HIGH);
}
#endif

#if AP_MISSION_ENABLED
void AP_AuxFunc::do_function_clear_wp(const SwitchPos ch_flag)
{
    if (ch_flag == SwitchPos::HIGH) {
        AP::mission().clear();
    }
}
#endif  // AP_MISSION_ENABLED

#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
void AP_AuxFunc::do_function_relay(const uint8_t relay, bool val)
{
    AP_ServoRelayEvents *servorelayevents = AP::servorelayevents();
    if (servorelayevents == nullptr) {
        return;
    }
    servorelayevents->do_set_relay(relay, val);
}
#endif

#if HAL_GENERATOR_ENABLED
void AP_AuxFunc::do_function_generator(const SwitchPos ch_flag)
{
    AP_Generator *generator = AP::generator();
    if (generator == nullptr) {
        return;
    }

    switch (ch_flag) {
    case SwitchPos::LOW:
        generator->stop();
        break;
    case SwitchPos::MIDDLE:
        generator->idle();
        break;
    case SwitchPos::HIGH:
        generator->run();
        break;
    }
}
#endif

#if HAL_SPRAYER_ENABLED
void AP_AuxFunc::do_function_sprayer(const SwitchPos ch_flag)
{
    AC_Sprayer *sprayer = AP::sprayer();
    if (sprayer == nullptr) {
        return;
    }
    sprayer->run(ch_flag == SwitchPos::HIGH);
    // if we are disarmed the pilot must want to test the pump
    sprayer->test_pump((ch_flag == SwitchPos::HIGH) && !hal.util->get_soft_armed());
}
#endif // HAL_SPRAYER_ENABLED

#if AP_GRIPPER_ENABLED
void AP_AuxFunc::do_function_gripper(const SwitchPos ch_flag)
{
    AP_Gripper &gripper = AP::gripper();

    switch (ch_flag) {
    case SwitchPos::LOW:
        gripper.release();
        break;
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::HIGH:
        gripper.grab();
        break;
    }
}
#endif  // AP_GRIPPER_ENABLED

void AP_AuxFunc::do_function_lost_vehicle_sound(const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        AP_Notify::flags.vehicle_lost = true;
        break;
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::LOW:
        AP_Notify::flags.vehicle_lost = false;
        break;
    }
}

void AP_AuxFunc::do_function_rc_override_enable(const SwitchPos ch_flag)
{
#if AP_RC_CHANNEL_ENABLED
    switch (ch_flag) {
    case SwitchPos::HIGH: {
        rc().set_gcs_overrides_enabled(true);
        break;
    }
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::LOW: {
        rc().set_gcs_overrides_enabled(false);
        break;
    }
    }
#endif  // AP_RC_CHANNEL_ENABLED
}

#if AP_MISSION_ENABLED
void AP_AuxFunc::do_function_mission_reset(const SwitchPos ch_flag)
{
    if (ch_flag != SwitchPos::HIGH) {
        return;
    }
    AP::mission().reset();
}
#endif

void AP_AuxFunc::do_function_fft_notch_tune(const SwitchPos ch_flag)
{
#if HAL_GYROFFT_ENABLED
    AP_GyroFFT *fft = AP::fft();
    if (fft == nullptr) {
        return;
    }

    switch (ch_flag) {
    case SwitchPos::HIGH:
        fft->start_notch_tune();
        break;
    case SwitchPos::MIDDLE:
    case SwitchPos::LOW:
        fft->stop_notch_tune();
        break;
    }
#endif
}

/**
 * Perform the RETRACT_MOUNT 1/2 process.
 *
 * @param [in] ch_flag  Position of the switch. HIGH, MIDDLE and LOW.
 * @param [in] instance 0: RETRACT MOUNT 1 <br>
 *                      1: RETRACT MOUNT 2
*/
#if HAL_MOUNT_ENABLED
void AP_AuxFunc::do_function_retract_mount(const SwitchPos ch_flag, const uint8_t instance)
{
    AP_Mount *mount = AP::mount();
    if (mount == nullptr) {
        return;
    }
    switch (ch_flag) {
    case SwitchPos::HIGH:
        mount->set_mode(instance, AP_Mount::Mode::RETRACT);
        break;
    case SwitchPos::MIDDLE:
        // nothing
        break;
    case SwitchPos::LOW:
        mount->set_mode_to_default(instance);
        break;
    }
}
#endif  // HAL_MOUNT_ENABLED

bool AP_AuxFunc::run_function(Function ch_option, SwitchPos pos, Trigger::Source source, uint16_t source_index)
{
#if AP_EXTERNAL_BINDING_ENABLED
    set_cached(ch_option, pos);
#endif

    const Trigger trigger {
        func: ch_option,
        pos: pos,
        source: source,
        source_index: source_index,
    };

    const bool ret = do_function(trigger);

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: AUXF
    // @Description: Auxiliary function invocation information
    // @Field: TimeUS: Time since system startup
    // @Field: function: ID of triggered function
    // @FieldValueEnum: function: AP_AuxFunc::Function
    // @Field: pos: switch position when function triggered
    // @FieldValueEnum: pos: AP_AuxFunc::SwitchPos
    // @Field: source: source of auxiliary function invocation
    // @FieldValueEnum: source: AP_AuxFunc::Trigger::Source
    // @Field: index: index within source. 0 indexed. Invalid for scripting.
    // @Field: result: true if function was successful
    AP::logger().Write(
        "AUXF",
        "TimeUS,function,pos,source,index,result",
        "s#----",
        "F-----",
        "QHBBHB",
        AP_HAL::micros64(),
        uint16_t(ch_option),
        uint8_t(pos),
        uint8_t(source),
        source_index,
        uint8_t(ret)
    );
#endif

    return ret;
}

bool AP_AuxFunc::do_function(const Trigger &trigger)
{
    const Function &ch_option = trigger.func;
    const SwitchPos &ch_flag = trigger.pos;

    switch (ch_option) {
#if AP_FENCE_ENABLED
    case Function::FENCE:
        do_function_fence(ch_flag);
        break;
#endif

#if AP_GRIPPER_ENABLED
    case Function::GRIPPER:
        do_function_gripper(ch_flag);
        break;
#endif

    case Function::RC_OVERRIDE_ENABLE:
        // Allow or disallow RC_Override
        do_function_rc_override_enable(ch_flag);
        break;

    case Function::AVOID_PROXIMITY:
        do_function_avoid_proximity(ch_flag);
        break;

#if AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED
    case Function::RELAY:
        do_function_relay(0, ch_flag == SwitchPos::HIGH);
        break;
    case Function::RELAY2:
        do_function_relay(1, ch_flag == SwitchPos::HIGH);
        break;
    case Function::RELAY3:
        do_function_relay(2, ch_flag == SwitchPos::HIGH);
        break;
    case Function::RELAY4:
        do_function_relay(3, ch_flag == SwitchPos::HIGH);
        break;
    case Function::RELAY5:
        do_function_relay(4, ch_flag == SwitchPos::HIGH);
        break;
    case Function::RELAY6:
        do_function_relay(5, ch_flag == SwitchPos::HIGH);
        break;
#endif  // AP_SERVORELAYEVENTS_ENABLED && AP_RELAY_ENABLED

#if AP_CAMERA_RUNCAM_ENABLED
    case Function::RUNCAM_CONTROL:
        do_function_runcam_control(ch_flag);
        break;

    case Function::RUNCAM_OSD_CONTROL:
        do_function_runcam_osd_control(ch_flag);
        break;
#endif

#if AP_MISSION_ENABLED
    case Function::CLEAR_WP:
        do_function_clear_wp(ch_flag);
        break;
    case Function::MISSION_RESET:
        do_function_mission_reset(ch_flag);
        break;
#endif

#if AP_ADSB_AVOIDANCE_ENABLED
    case Function::AVOID_ADSB:
        do_function_avoid_adsb(ch_flag);
        break;
#endif  // AP_ADSB_AVOIDANCE_ENABLED

    case Function::FFT_NOTCH_TUNE:
        do_function_fft_notch_tune(ch_flag);
        break;

#if HAL_GENERATOR_ENABLED
    case Function::GENERATOR:
        do_function_generator(ch_flag);
        break;
#endif

#if AP_BATTERY_ENABLED
    case Function::BATTERY_MPPT_ENABLE:
        if (ch_flag != SwitchPos::MIDDLE) {
            AP::battery().set_powered_state_to_all(ch_flag == SwitchPos::HIGH);
        }
        break;
#endif

#if HAL_SPRAYER_ENABLED
    case Function::SPRAYER:
        do_function_sprayer(ch_flag);
        break;
#endif

    case Function::LOST_VEHICLE_SOUND:
        do_function_lost_vehicle_sound(ch_flag);
        break;

#if AP_ARMING_ENABLED
    case Function::ARMDISARM:
        do_function_armdisarm(ch_flag);
        break;

    case Function::DISARM:
        if (ch_flag == SwitchPos::HIGH) {
            AP::arming().disarm(AP_Arming::Method::AUXSWITCH);
        }
        break;
#endif

    case Function::COMPASS_LEARN:
        if (ch_flag == SwitchPos::HIGH) {
            Compass &compass = AP::compass();
            compass.set_learn_type(Compass::LearnType::INFLIGHT, false);
        }
        break;

#if AP_LANDINGGEAR_ENABLED
    case Function::LANDING_GEAR: {
        AP_LandingGear *lg = AP_LandingGear::get_singleton();
        if (lg == nullptr) {
            break;
        }
        switch (ch_flag) {
        case SwitchPos::LOW:
            lg->set_position(AP_LandingGear::LandingGear_Deploy);
            break;
        case SwitchPos::MIDDLE:
            // nothing
            break;
        case SwitchPos::HIGH:
            lg->set_position(AP_LandingGear::LandingGear_Retract);
            break;
        }
        break;
    }
#endif

#if AP_GPS_ENABLED
    case Function::GPS_DISABLE:
        AP::gps().force_disable(ch_flag == SwitchPos::HIGH);
#if AP_EXTERNAL_AHRS_ENABLED
        AP::externalAHRS().set_gnss_disable(ch_flag == SwitchPos::HIGH);
#endif
        break;

    case Function::GPS_DISABLE_YAW:
        AP::gps().set_force_disable_yaw(ch_flag == SwitchPos::HIGH);
        break;
#endif  // AP_GPS_ENABLED

#if AP_AIRSPEED_ENABLED
    case Function::DISABLE_AIRSPEED_USE: {
        AP_Airspeed &airspeed = AP::airspeed();
        switch (ch_flag) {
        case SwitchPos::HIGH:
            airspeed.force_disable_use(true);
            break;
        case SwitchPos::MIDDLE:
            break;
        case SwitchPos::LOW:
            airspeed.force_disable_use(false);
            break;
        }
        break;
    }
#endif

    case Function::MOTOR_ESTOP:
        switch (ch_flag) {
        case SwitchPos::HIGH: {
            SRV_Channels::set_emergency_stop(true);
            break;
        }
        case SwitchPos::MIDDLE:
            // nothing
            break;
        case SwitchPos::LOW: {
            SRV_Channels::set_emergency_stop(false);
            break;
        }
        }
        break;

#if HAL_VISUALODOM_ENABLED
    case Function::VISODOM_ALIGN:
        if (ch_flag == SwitchPos::HIGH) {
            AP_VisualOdom *visual_odom = AP::visualodom();
            if (visual_odom != nullptr) {
                visual_odom->request_align_yaw_to_ahrs();
            }
        }
        break;
#endif

#if AP_AHRS_ENABLED
    case Function::EKF_SOURCE_SET: {
        AP_NavEKF_Source::SourceSetSelection source_set = AP_NavEKF_Source::SourceSetSelection::PRIMARY;
        switch (ch_flag) {
        case SwitchPos::LOW:
            // low switches to primary source
            source_set = AP_NavEKF_Source::SourceSetSelection::PRIMARY;
            break;
        case SwitchPos::MIDDLE:
            // middle switches to secondary source
            source_set = AP_NavEKF_Source::SourceSetSelection::SECONDARY;
            break;
        case SwitchPos::HIGH:
            // high switches to tertiary source
            source_set = AP_NavEKF_Source::SourceSetSelection::TERTIARY;
            break;
        }
        if (!AP::ahrs().set_posvelyaw_source_set(source_set)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF Source Set %u refused: check EK3_SRC_OPTIONS", uint8_t(source_set)+1);
            return false;
        }
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Using EKF Source Set %u", uint8_t(source_set)+1);
        break;
    }
#endif  // AP_AHRS_ENABLED

#if AP_OPTICALFLOW_CALIBRATOR_ENABLED
    case Function::OPTFLOW_CAL: {
        AP_OpticalFlow *optflow = AP::opticalflow();
        if (optflow == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "OptFlow Cal: failed sensor not enabled");
            break;
        }
        if (ch_flag == SwitchPos::HIGH) {
            optflow->start_calibration();
        } else {
            optflow->stop_calibration();
        }
        break;
    }
#endif

#if AP_INERTIALSENSOR_KILL_IMU_ENABLED
    case Function::KILL_IMU1:
        AP::ins().kill_imu(0, ch_flag == SwitchPos::HIGH);
        break;

    case Function::KILL_IMU2:
        AP::ins().kill_imu(1, ch_flag == SwitchPos::HIGH);
        break;

    case Function::KILL_IMU3:
        AP::ins().kill_imu(2, ch_flag == SwitchPos::HIGH);
        break;
#endif  // AP_INERTIALSENSOR_KILL_IMU_ENABLED

#if AP_CAMERA_ENABLED
    case Function::CAMERA_TRIGGER:
        do_function_camera_trigger(ch_flag);
        break;

    case Function::CAM_MODE_TOGGLE: {
        // Momentary switch to for cycling camera modes
        AP_Camera *camera = AP_Camera::get_singleton();
        if (camera == nullptr) {
            break;
        }
        switch (ch_flag) {
        case SwitchPos::LOW:
            // nothing
            break;
        case SwitchPos::MIDDLE:
            // nothing
            break;
        case SwitchPos::HIGH:
            camera->cam_mode_toggle();
            break;
        }
        break;
    }
    case Function::CAMERA_REC_VIDEO:
        return do_function_record_video(ch_flag);

    case Function::CAMERA_ZOOM:
        return do_function_camera_zoom(ch_flag);

    case Function::CAMERA_MANUAL_FOCUS:
        return do_function_camera_manual_focus(ch_flag);

    case Function::CAMERA_AUTO_FOCUS:
        return do_function_camera_auto_focus(ch_flag);

    case Function::CAMERA_IMAGE_TRACKING:
        return do_function_camera_image_tracking(ch_flag);

#if AP_CAMERA_SET_CAMERA_SOURCE_ENABLED
    case Function::CAMERA_LENS:
        return do_function_camera_lens(ch_flag);
#endif // AP_CAMERA_SET_CAMERA_SOURCE_ENABLED
#endif // AP_CAMERA_ENABLED

#if HAL_MOUNT_ENABLED
    case Function::RETRACT_MOUNT1:
        do_function_retract_mount(ch_flag, 0);
        break;

    case Function::RETRACT_MOUNT2:
        do_function_retract_mount(ch_flag, 1);
        break;

    case Function::MOUNT_YAW_LOCK: {
        AP_Mount *mount = AP::mount();
        if (mount == nullptr) {
            break;
        }
        mount->set_yaw_lock(ch_flag == SwitchPos::HIGH);
        break;
    }

    case Function::MOUNT_RP_LOCK: {
        AP_Mount *mount = AP::mount();
        if (mount == nullptr) {
            break;
        }
        //low is FPV:no ef locks,high is HORIZON lock:roll/pitch ef lock,middle is only pitch ef lock
        switch (ch_flag) {
        case SwitchPos::HIGH:
            mount->set_roll_lock(true);
            mount->set_pitch_lock(true);
            break;
        case SwitchPos::MIDDLE:
            mount->set_roll_lock(false);
            mount->set_pitch_lock(true);
            break;
        case SwitchPos::LOW:
            mount->set_roll_lock(false);
            mount->set_pitch_lock(false);
            break;
        }
        break;
    }
#if AP_MOUNT_POI_LOCK_ENABLED
   case Function::MOUNT_POI_LOCK: {
        AP_Mount *mount = AP::mount();
        if (mount == nullptr) {
            break;
        }
        switch (ch_flag) {
        case SwitchPos::HIGH:
            mount->set_poi_lock();
            break;
        case SwitchPos::MIDDLE:
            mount->suspend_poi_lock();
            break;
        case SwitchPos::LOW:
            mount->clear_poi_lock();
            break;
        }
        break;
    }
#endif // AP_MOUNT_POI_LOCK_ENABLED

    case Function::MOUNT_LRF_ENABLE: {
        AP_Mount *mount = AP::mount();
        if (mount == nullptr) {
            break;
        }
        mount->set_rangefinder_enable(0, ch_flag == SwitchPos::HIGH);
        break;
    }
#endif

#if HAL_LOGGING_ENABLED
    case Function::LOG_PAUSE: {
        AP_Logger *logger = AP_Logger::get_singleton();
        switch (ch_flag) {
        case SwitchPos::LOW:
            logger->log_pause(false);
            break;
        case SwitchPos::MIDDLE:
            // nothing
            break;
        case SwitchPos::HIGH:
            logger->log_pause(true);
            break;
        }
        break;
    }
#endif

#if COMPASS_CAL_ENABLED
    case Function::MAG_CAL: {
        Compass &compass = AP::compass();
        switch (ch_flag) {
        case SwitchPos::LOW:
            compass.cancel_calibration_all();
            break;
        case SwitchPos::MIDDLE:
            // nothing
            break;
        case SwitchPos::HIGH:
            if (!hal.util->get_soft_armed()) {
                const bool retry = true;
                const bool autosave = true;
                const float delay = 5.0;
                const bool autoreboot = false;
                compass.start_calibration_all(retry, autosave, delay, autoreboot);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Disarm to allow compass calibration");
            }
            break;
        }
        break;
    }
#endif

#if AP_ARMING_ENABLED
    case Function::ARM_EMERGENCY_STOP: {
        switch (ch_flag) {
        case SwitchPos::HIGH:
            // request arm, disable emergency motor stop
            SRV_Channels::set_emergency_stop(false);
            AP::arming().arm(AP_Arming::Method::AUXSWITCH, true);
            break;
        case SwitchPos::MIDDLE:
            // disable emergency motor stop
            SRV_Channels::set_emergency_stop(false);
            break;
        case SwitchPos::LOW:
            // enable emergency motor stop
            SRV_Channels::set_emergency_stop(true);
            break;
        }
        break;
    }
#endif  // AP_ARMING_ENABLED

#if AP_AHRS_ENABLED
    case Function::EKF_LANE_SWITCH:
        // used to test emergency lane switch
        AP::ahrs().check_lane_switch();
        break;

    case Function::EKF_YAW_RESET:
        // used to test emergency yaw reset
        AP::ahrs().request_yaw_reset();
        break;

#if AP_AHRS_EKF_RESET_ENABLED
    case Function::EKF_RESET:
        if (ch_flag == SwitchPos::HIGH) {
            // only allowed while disarmed - resetting the EKF in flight would
            // discard the in-flight state estimate
            if (hal.util->get_soft_armed()) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF reset ignored: vehicle armed");
            } else if (AP::ahrs().reset_configured_backend()) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF bootstrap reset performed");
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF bootstrap reset failed");
            }
        }
        break;
#endif  // AP_AHRS_EKF_RESET_ENABLED

    case Function::AHRS_TYPE: {
#if HAL_NAVEKF3_AVAILABLE && AP_EXTERNAL_AHRS_ENABLED
        AP::ahrs().set_ekf_type(ch_flag==SwitchPos::HIGH? AP_AHRS::EKFType::EXTERNAL : AP_AHRS::EKFType::THREE);
#endif
        break;
    }
#endif  // AP_AHRS_ENABLED

#if HAL_TORQEEDO_ENABLED
    // clear torqeedo error
    case Function::TORQEEDO_CLEAR_ERR: {
        if (ch_flag == SwitchPos::HIGH) {
            AP_Torqeedo *torqeedo = AP_Torqeedo::get_singleton();
            if (torqeedo != nullptr) {
                torqeedo->clear_motor_error();
            }
        }
        break;
    }
#endif

#if AP_SCRIPTING_LUA_ENABLED
    case Function::STOP_RESTART_SCRIPTING: {
        AP_Scripting *scr = AP::scripting();
        if (scr != nullptr) {
            switch (ch_flag) {
            case SwitchPos::HIGH:
                scr->stop();
                break;
            case SwitchPos::MIDDLE:
                break;
            case SwitchPos::LOW:
                scr->restart_all();
                break;
            }
        }
        break;
    }
#endif

// do nothing for these functions
#if HAL_MOUNT_ENABLED
    case Function::MOUNT1_ROLL:
    case Function::MOUNT1_PITCH:
    case Function::MOUNT1_YAW:
    case Function::MOUNT2_ROLL:
    case Function::MOUNT2_PITCH:
    case Function::MOUNT2_YAW:
#endif
#if AP_EXTERNAL_BINDING_ENABLED
    case Function::SCRIPTING_1:
    case Function::SCRIPTING_2:
    case Function::SCRIPTING_3:
    case Function::SCRIPTING_4:
    case Function::SCRIPTING_5:
    case Function::SCRIPTING_6:
    case Function::SCRIPTING_7:
    case Function::SCRIPTING_8:
    case Function::SCRIPTING_9:
    case Function::SCRIPTING_10:
    case Function::SCRIPTING_11:
    case Function::SCRIPTING_12:
    case Function::SCRIPTING_13:
    case Function::SCRIPTING_14:
    case Function::SCRIPTING_15:
    case Function::SCRIPTING_16:
#endif
        break;

#if HAL_GENERATOR_ENABLED
    case Function::LOWEHEISER_THROTTLE:
    case Function::LOWEHEISER_STARTER:
        // monitored by the library itself
        break;
#endif

    default:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Invalid channel option (%u)", (unsigned int)ch_option);
        return false;
    }

    return true;
}

#if AP_EXTERNAL_BINDING_ENABLED
/*
  implement aux function cache for scripting
 */

/*
  get last aux cached value for scripting. Returns false if never set, otherwise 0,1,2
*/
bool AP_AuxFunc::get_cached(Function aux_fn, uint8_t &pos)
{
    const uint16_t aux_idx = uint16_t(aux_fn);
    if (aux_idx >= unsigned(Function::AUX_FUNCTION_MAX)) {
        return false;
    }
    WITH_SEMAPHORE(aux_cache_sem);
    uint8_t v = aux_cached.get(aux_idx*2) | (aux_cached.get(aux_idx*2+1)<<1);
    if (v == 0) {
        // never been set
        return false;
    }
    pos = v-1;
    return true;
}

/*
  set cached value of an aux function
 */
void AP_AuxFunc::set_cached(Function aux_fn, SwitchPos pos)
{
    const uint16_t aux_idx = uint16_t(aux_fn);
    if (aux_idx < unsigned(Function::AUX_FUNCTION_MAX)) {
        WITH_SEMAPHORE(aux_cache_sem);
        uint8_t v = unsigned(pos)+1;
        aux_cached.setonoff(aux_idx*2, v&1);
        aux_cached.setonoff(aux_idx*2+1, v>>1);
    }
}
#endif // AP_EXTERNAL_BINDING_ENABLED

namespace AP {

AP_AuxFunc &auxfunc()
{
    return *AP_AuxFunc::get_singleton();
}

};

#endif  // AP_AUXFUNC_ENABLED
