#include "Plane.h"

#include "AP_AuxFunc_Plane.h"
#include "qautotune.h"

void AP_AuxFunc_Plane::do_function_change_mode(const Mode::Number number,
                                               const SwitchPos ch_flag)
{
    switch(ch_flag) {
    case SwitchPos::HIGH: {
        // engage mode (if not possible we remain in current flight mode)
        IGNORE_RETURN(plane.set_mode_by_number(number, ModeReason::AUX_FUNCTION));
        break;
    }
    default:
        // return to flight mode switch's flight mode if we are currently
        // in this mode
        if (plane.control_mode->mode_number() == number) {
            rc().reset_mode_switch();
        }
    }
}

#if HAL_QUADPLANE_ENABLED
void AP_AuxFunc_Plane::do_function_q_assist_state(SwitchPos ch_flag)
{
    switch(ch_flag) {
        case SwitchPos::HIGH:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Force enabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::FORCE_ENABLED);
            break;

        case SwitchPos::MIDDLE:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Enabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::ASSIST_ENABLED);
            break;

        case SwitchPos::LOW:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Disabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::ASSIST_DISABLED);
            break;
    }
}
#endif  // HAL_QUADPLANE_ENABLED

void AP_AuxFunc_Plane::do_function_crow_mode(SwitchPos ch_flag)
{
        switch(ch_flag) {
        case SwitchPos::HIGH:
            plane.crow_mode = Plane::CrowMode::CROW_DISABLED;
            gcs().send_text(MAV_SEVERITY_INFO, "Crow Flaps Disabled");
            break;
        case SwitchPos::MIDDLE:
            gcs().send_text(MAV_SEVERITY_INFO, "Progressive Crow Flaps");
            plane.crow_mode = Plane::CrowMode::PROGRESSIVE;
            break;
        case SwitchPos::LOW:
            plane.crow_mode = Plane::CrowMode::NORMAL;
            gcs().send_text(MAV_SEVERITY_INFO, "Normal Crow Flaps");
            break;
        }
}

#if HAL_SOARING_ENABLED
void AP_AuxFunc_Plane::do_function_soaring_3pos(SwitchPos ch_flag)
{
    SoaringController::ActiveStatus desired_state = SoaringController::ActiveStatus::SOARING_DISABLED;

    switch (ch_flag) {
        case SwitchPos::LOW:
            desired_state = SoaringController::ActiveStatus::SOARING_DISABLED;
            break;
        case SwitchPos::MIDDLE:
            desired_state = SoaringController::ActiveStatus::MANUAL_MODE_CHANGE;
            break;
        case SwitchPos::HIGH:
            desired_state = SoaringController::ActiveStatus::AUTO_MODE_CHANGE;
            break;
        }

    plane.g2.soaring_controller.set_pilot_desired_state(desired_state);
}
#endif

void AP_AuxFunc_Plane::do_function_flare(SwitchPos ch_flag)
{
        switch(ch_flag) {
        case SwitchPos::HIGH:
            plane.flare_mode = Plane::FlareMode::ENABLED_PITCH_TARGET;
            break;
        case SwitchPos::MIDDLE:
            plane.flare_mode = Plane::FlareMode::ENABLED_NO_PITCH_TARGET;
            break;
        case SwitchPos::LOW:
            plane.flare_mode = Plane::FlareMode::FLARE_DISABLED;
            break;
        }
}

void AP_AuxFunc_Plane::init_function(const Function ch_option,
                                     const SwitchPos ch_flag,
                                     const uint16_t source_index)
{
    switch(ch_option) {
    // the following functions do not need to be initialised:
    case Function::AUTO:
    case Function::CIRCLE:
    case Function::ACRO:
    case Function::TRAINING:
    case Function::FLAP:
    case Function::GUIDED:
    case Function::INVERTED:
    case Function::LOITER:
    case Function::MANUAL:
    case Function::RTL:
    case Function::TAKEOFF:
    case Function::FBWA:
    case Function::AIRBRAKE:
#if HAL_QUADPLANE_ENABLED
    case Function::QRTL:
    case Function::QSTABILIZE:
#endif
    case Function::FWD_THR:
    case Function::LANDING_FLARE:
#if HAL_PARACHUTE_ENABLED
    case Function::PARACHUTE_RELEASE:
#endif
    case Function::MODE_SWITCH_RESET:
    case Function::CRUISE:
#if HAL_QUADPLANE_ENABLED
    case Function::ARMDISARM_AIRMODE:
#endif
    case Function::PLANE_AUTO_LANDING_ABORT:
    case Function::TRIM_TO_CURRENT_SERVO_RC:
    case Function::EMERGENCY_LANDING_EN:
    case Function::FW_AUTOTUNE:
    case Function::VFWD_THR_OVERRIDE:
    case Function::PRECISION_LOITER:
#if QAUTOTUNE_ENABLED
    case Function::AUTOTUNE_TEST_GAINS:
#endif
#if AP_QUICKTUNE_ENABLED
    case Function::QUICKTUNE:
#endif
#if MODE_AUTOLAND_ENABLED
    case Function::AUTOLAND:
#endif
#if AP_PLANE_SYSTEMID_ENABLED
    case Function::SYSTEMID:
#endif
        break;
    case Function::SOARING:
#if HAL_QUADPLANE_ENABLED
    case Function::Q_ASSIST:
    case Function::AIRMODE:
    case Function::WEATHER_VANE_ENABLE:
#endif
#if AP_AIRSPEED_AUTOCAL_ENABLE
    case Function::ARSPD_CALIBRATE:
#endif
    case Function::TER_DISABLE:
    case Function::CROW_SELECT:
    case Function::FBWA_TAILDRAGGER:
#if AP_ICENGINE_ENABLED
    case Function::ICE_START_STOP:
#endif
#if AP_PLANE_CUSTOMCONTROL_ENABLED
    case Function::CUSTOM_CONTROLLER:
#endif // AP_PLANE_CUSTOMCONTROL_ENABLED
        run_function(ch_option, ch_flag, Trigger::Source::INIT, source_index);
        break;

    case Function::REVERSE_THROTTLE:
        plane.have_reverse_throttle_rc_option = true;
        // setup input throttle as a range. This is needed as init_function is called
        // after set_control_channels()
        if (plane.channel_throttle) {
            plane.channel_throttle->set_range(100);
        }
        // note that we don't call do_function() here as we don't
        // want to startup with reverse thrust
        break;

    default:
        // handle in parent class
        AP_AuxFunc::init_function(ch_option, ch_flag, source_index);
        break;
    }
}

// do_function - implement the function invoked by auxiliary switches
bool AP_AuxFunc_Plane::do_function(const Trigger &trigger)
{
    const Function &ch_option = trigger.func;
    const SwitchPos &ch_flag = trigger.pos;

    switch(ch_option) {
    case Function::INVERTED:
        plane.inverted_flight = (ch_flag == SwitchPos::HIGH);
        break;

    case Function::REVERSE_THROTTLE:
        plane.reversed_throttle = (ch_flag == SwitchPos::HIGH);
        gcs().send_text(MAV_SEVERITY_INFO, "RevThrottle: %s", plane.reversed_throttle?"ENABLE":"DISABLE");
        break;

    case Function::AUTO:
        do_function_change_mode(Mode::Number::AUTO, ch_flag);
        break;

    case Function::CIRCLE:
        do_function_change_mode(Mode::Number::CIRCLE, ch_flag);
        break;

    case Function::ACRO:
        do_function_change_mode(Mode::Number::ACRO, ch_flag);
        break;

    case Function::TRAINING:
        do_function_change_mode(Mode::Number::TRAINING, ch_flag);
        break;

    case Function::LOITER:
        do_function_change_mode(Mode::Number::LOITER, ch_flag);
        break;

    case Function::GUIDED:
        do_function_change_mode(Mode::Number::GUIDED, ch_flag);
        break;

    case Function::MANUAL:
        do_function_change_mode(Mode::Number::MANUAL, ch_flag);
        break;

    case Function::RTL:
        do_function_change_mode(Mode::Number::RTL, ch_flag);
        break;

    case Function::TAKEOFF:
        do_function_change_mode(Mode::Number::TAKEOFF, ch_flag);
        break;

    case Function::FBWA:
        do_function_change_mode(Mode::Number::FLY_BY_WIRE_A, ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case Function::QRTL:
        do_function_change_mode(Mode::Number::QRTL, ch_flag);
        break;

    case Function::QSTABILIZE:
        do_function_change_mode(Mode::Number::QSTABILIZE, ch_flag);
        break;

    case Function::VFWD_THR_OVERRIDE: {
        const bool enable = (ch_flag == SwitchPos::HIGH);
        if (enable != plane.quadplane.vfwd_enable_active) {
            plane.quadplane.vfwd_enable_active = enable;
            gcs().send_text(MAV_SEVERITY_INFO, "QFwdThr: %s", enable?"ON":"OFF");
        }
        break;
    }
#endif

#if HAL_SOARING_ENABLED
    case Function::SOARING:
        do_function_soaring_3pos(ch_flag);
        break;
#endif

    case Function::FBWA_TAILDRAGGER:
        plane.mode_fbwa.set_tdrag_switch(ch_flag == SwitchPos::HIGH);
        break;

    case Function::FLAP:
    case Function::AIRBRAKE:
        break; // input labels, nothing to do

#if HAL_QUADPLANE_ENABLED
    case Function::Q_ASSIST:
        do_function_q_assist_state(ch_flag);
        break;
#endif

    case Function::FWD_THR:
        break; // VTOL forward throttle input label, nothing to do

    case Function::TER_DISABLE:
            switch (ch_flag) {
            case SwitchPos::HIGH:
                plane.non_auto_terrain_disable = true;
                if (plane.control_mode->allows_terrain_disable()) {
                    plane.set_target_altitude_current();
                }
                break;
            case SwitchPos::MIDDLE:
                break;
            case SwitchPos::LOW:
                plane.non_auto_terrain_disable = false;
                if (plane.control_mode->allows_terrain_disable()) {
                    plane.set_target_altitude_current();
                }
                break;
            }
            gcs().send_text(MAV_SEVERITY_INFO, "NON AUTO TERRN: %s", plane.non_auto_terrain_disable?"OFF":"ON");
        break;

    case Function::CROW_SELECT:
        do_function_crow_mode(ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case Function::AIRMODE:
        switch (ch_flag) {
        case SwitchPos::HIGH:
            plane.quadplane.air_mode = AirMode::ON;
            plane.quadplane.throttle_wait = false;
            break;
        case SwitchPos::MIDDLE:
            break;
        case SwitchPos::LOW:
            plane.quadplane.air_mode = AirMode::OFF;
            break;
        }
        break;
#endif

#if AP_AIRSPEED_AUTOCAL_ENABLE
    case Function::ARSPD_CALIBRATE:
        switch (ch_flag) {
        case SwitchPos::HIGH:
            plane.airspeed.set_calibration_enabled(true);
            break;
        case SwitchPos::MIDDLE:
            break;
        case SwitchPos::LOW:
            plane.airspeed.set_calibration_enabled(false);
            break;
        }
        break;
#endif

    case Function::LANDING_FLARE:
        do_function_flare(ch_flag);
        break;

#if HAL_PARACHUTE_ENABLED
    case Function::PARACHUTE_RELEASE:
        if (ch_flag == SwitchPos::HIGH) {
            plane.parachute_manual_release();
        }
        break;
#endif

    case Function::MODE_SWITCH_RESET:
        rc().reset_mode_switch();
        break;

    case Function::CRUISE:
        do_function_change_mode(Mode::Number::CRUISE, ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case Function::ARMDISARM_AIRMODE:
        AP_AuxFunc::do_function_armdisarm(ch_flag);
        if (plane.arming.is_armed()) {
            plane.quadplane.air_mode = AirMode::ON;
            plane.quadplane.throttle_wait = false;
        }
        break;

    case Function::WEATHER_VANE_ENABLE: {
        if (plane.quadplane.weathervane != nullptr) {
            switch (ch_flag) {
                case SwitchPos::HIGH:
                    plane.quadplane.weathervane->allow_weathervaning(true);
                    break;
                case SwitchPos::MIDDLE:
                    // nothing
                    break;
                case SwitchPos::LOW:
                    plane.quadplane.weathervane->allow_weathervaning(false);
                    break;
            }
        }
        break;
    }
#endif

    case Function::PLANE_AUTO_LANDING_ABORT:
        switch(ch_flag) {
        case SwitchPos::HIGH:
            IGNORE_RETURN(plane.trigger_land_abort(0));
            break;
        case SwitchPos::MIDDLE:
        case SwitchPos::LOW:
            break;
        }
        break;

    case Function::TRIM_TO_CURRENT_SERVO_RC:
        if (ch_flag == SwitchPos::HIGH) {
            plane.trim_radio();
        }
        break;

    case Function::EMERGENCY_LANDING_EN:
        switch (ch_flag) {
        case SwitchPos::HIGH:
            plane.emergency_landing = true;
            break;
        case SwitchPos::MIDDLE:
            break;
        case SwitchPos::LOW:
            plane.emergency_landing = false;
            break;
        }
        break;

    case Function::FW_AUTOTUNE:
        if (ch_flag == SwitchPos::HIGH && plane.control_mode->mode_allows_autotuning()) {
           plane.autotune_enable(true);
        } else if (ch_flag == SwitchPos::HIGH) {
           GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Autotuning not allowed in this mode!");
        } else {
           plane.autotune_enable(false);
        }
        break;

#if AP_PLANE_CUSTOMCONTROL_ENABLED
        case Function::CUSTOM_CONTROLLER:
            plane.custom_control.set_custom_controller(ch_flag == SwitchPos::HIGH);
            break;
#endif // AP_PLANE_CUSTOMCONTROL_ENABLED

    case Function::PRECISION_LOITER:
        // handled by lua scripting, just ignore here
        break;

#if QAUTOTUNE_ENABLED
    case Function::AUTOTUNE_TEST_GAINS:
        plane.quadplane.qautotune.do_aux_function(ch_flag);
        break;
#endif

#if AP_QUICKTUNE_ENABLED
    case Function::QUICKTUNE:
        plane.quicktune.update_switch_pos(ch_flag);
        break;
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    case Function::SYSTEMID:
        if (ch_flag == SwitchPos::HIGH) {
            plane.g2.systemid.start();
        } else if (ch_flag == SwitchPos::LOW) {
            plane.g2.systemid.stop();
        }
        break;
#endif

#if AP_ICENGINE_ENABLED
    case Function::ICE_START_STOP:
        plane.g2.ice_control.do_aux_function(trigger);
        break;
#endif

#if MODE_AUTOLAND_ENABLED
    case Function::AUTOLAND:
        do_function_change_mode(Mode::Number::AUTOLAND, ch_flag);
        break;

#endif

    default:
        return AP_AuxFunc::do_function(trigger);
    }

    return true;
}
