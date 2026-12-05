#include "Rover.h"

#include "AP_AuxFunc_Rover.h"

// init_aux_switch_function - initialize aux functions
void AP_AuxFunc_Rover::init_function(const Function ch_option, const SwitchPos ch_flag, const uint16_t source_index)
{
    // init channel options
    switch (ch_option) {
    // the following functions do not need initialising:
    case Function::ACRO:
    case Function::AUTO:
    case Function::CIRCLE:
    case Function::FOLLOW:
    case Function::GUIDED:
    case Function::HOLD:
    case Function::LEARN_CRUISE:
    case Function::LOITER:
    case Function::MAINSAIL:
    case Function::MANUAL:
    case Function::PITCH:
    case Function::ROLL:
    case Function::WALKING_HEIGHT:
    case Function::RTL:
    case Function::SAILBOAT_TACK:
    case Function::TRIM_TO_CURRENT_SERVO_RC:
    case Function::SAVE_WP:
    case Function::SIMPLE:
    case Function::SMART_RTL:
    case Function::STEERING:
    case Function::WIND_VANE_DIR_OFSSET:
        break;
    case Function::SAILBOAT_MOTOR_3POS:
        do_function_sailboat_motor_3pos(ch_flag);
        break;
    default:
        AP_AuxFunc::init_function(ch_option, ch_flag, source_index);
        break;
    }
}

void AP_AuxFunc_Rover::do_function_change_mode(Mode &mode,
        const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        rover.set_mode(mode, ModeReason::AUX_FUNCTION);
        break;
    case SwitchPos::MIDDLE:
        // do nothing
        break;
    case SwitchPos::LOW:
        if (rover.control_mode == &mode) {
            rc().reset_mode_switch();
        }
    }
}

void AP_AuxFunc_Rover::add_waypoint_for_current_loc()
{
    // create new mission command
    AP_Mission::Mission_Command cmd = {};

    // set new waypoint to current location
    cmd.content.location = rover.current_loc;

    // make the new command to a waypoint
    cmd.id = MAV_CMD_NAV_WAYPOINT;

    // save command
    if (rover.mode_auto.mission.add_cmd(cmd)) {
        hal.console->printf("Added waypoint %u", (unsigned)rover.mode_auto.mission.num_commands());
    }
}

void AP_AuxFunc_Rover::do_function_sailboat_motor_3pos(const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        rover.g2.sailboat.set_motor_state(Sailboat::UseMotor::USE_MOTOR_ALWAYS);
        break;
    case SwitchPos::MIDDLE:
        rover.g2.sailboat.set_motor_state(Sailboat::UseMotor::USE_MOTOR_ASSIST);
        break;
    case SwitchPos::LOW:
        rover.g2.sailboat.set_motor_state(Sailboat::UseMotor::USE_MOTOR_NEVER);
        break;
    }
}

bool AP_AuxFunc_Rover::do_function(const Trigger &trigger)
{
    const Function &ch_option = trigger.func;
    const SwitchPos &ch_flag = trigger.pos;

    switch (ch_option) {
    case Function::DO_NOTHING:
        break;
    case Function::SAVE_WP:
        if (ch_flag == SwitchPos::HIGH) {
            // do nothing if in AUTO mode
            if (rover.control_mode == &rover.mode_auto) {
                break;
            }

            // if disarmed clear mission and set home to current location
            if (!rover.arming.is_armed()) {
                rover.mode_auto.mission.clear();
                GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "SaveWP: Mission cleared!");
                if (!rover.set_home_to_current_location(false)) {
                    // ignored
                }
                break;
            }
            add_waypoint_for_current_loc();
        }
        break;

    // learn cruise speed and throttle
    case Function::LEARN_CRUISE:
        if (ch_flag == SwitchPos::HIGH) {
            rover.cruise_learn_start();
        }
        break;

    // set mode to Manual
    case Function::MANUAL:
        do_function_change_mode(rover.mode_manual, ch_flag);
        break;

    // set mode to Acro
    case Function::ACRO:
        do_function_change_mode(rover.mode_acro, ch_flag);
        break;

    // set mode to Steering
    case Function::STEERING:
        do_function_change_mode(rover.mode_steering, ch_flag);
        break;

    // set mode to Hold
    case Function::HOLD:
        do_function_change_mode(rover.mode_hold, ch_flag);
        break;

    // set mode to Auto
    case Function::AUTO:
        do_function_change_mode(rover.mode_auto, ch_flag);
        break;

    // set mode to RTL
    case Function::RTL:
        do_function_change_mode(rover.mode_rtl, ch_flag);
        break;

    // set mode to SmartRTL
    case Function::SMART_RTL:
        do_function_change_mode(rover.mode_smartrtl, ch_flag);
        break;

    // set mode to Guided
    case Function::GUIDED:
        do_function_change_mode(rover.mode_guided, ch_flag);
        break;

    // Set mode to LOITER
    case Function::LOITER:
        do_function_change_mode(rover.mode_loiter, ch_flag);
        break;

#if MODE_FOLLOW_ENABLED
    // Set mode to Follow
    case Function::FOLLOW:
        do_function_change_mode(rover.mode_follow, ch_flag);
        break;
#endif

    // set mode to Simple
    case Function::SIMPLE:
        do_function_change_mode(rover.mode_simple, ch_flag);
        break;

    case Function::CIRCLE:
        do_function_change_mode(rover.g2.mode_circle, ch_flag);
        break;

    // trigger sailboat tack
    case Function::SAILBOAT_TACK:
        // any switch movement interpreted as request to tack
        rover.control_mode->handle_tack_request();
        break;

    // sailboat motor state 3pos
    case Function::SAILBOAT_MOTOR_3POS:
        do_function_sailboat_motor_3pos(ch_flag);
        break;

    // save steering trim
    case Function::TRIM_TO_CURRENT_SERVO_RC:
        if (!rover.g2.motors.have_skid_steering() && rover.arming.is_armed() &&
            (rover.control_mode != &rover.mode_loiter)
            && (rover.control_mode != &rover.mode_hold) && ch_flag == SwitchPos::HIGH) {
            SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_steering);
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Steering trim saved!");
        }
        break;

    // manual input, nothing to do
    case Function::MAINSAIL:
    case Function::PITCH:
    case Function::ROLL:
    case Function::WALKING_HEIGHT:
    case Function::WIND_VANE_DIR_OFSSET:
        break;

    default:
        return AP_AuxFunc::do_function(trigger);

    }

    return true;
}
