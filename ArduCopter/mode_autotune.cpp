#include "Copter.h"

/*
  autotune mode is a wrapper around the AC_AutoTune library
 */

#if AUTOTUNE_ENABLED

// the checks on whether autotune may start are in ModeAutoTune::_enter_checks
bool AutoTune::init()
{
    // use position hold while tuning if we were in QLOITER
    bool position_hold = (copter.flightmode->mode_number() == Mode::Number::LOITER || copter.flightmode->mode_number() == Mode::Number::POSHOLD);

    return init_internals(position_hold,
                          copter.attitude_control,
                          copter.pos_control,
                          copter.ahrs_view);
}

void AutoTune::run()
{
    // disarm when the landing detector says we've landed and spool state is ground idle
    if (copter.ap.land_complete && motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }

    // if not armed set throttle to zero and exit immediately
    if (copter.ap.land_complete) {
        copter.flightmode->make_safe_ground_handling();
        return;
    }

    // run autotune mode
    AC_AutoTune::run();
}


/*
  get stick input climb rate
 */
float AutoTune::get_desired_climb_rate_ms(void) const
{
    float target_climb_rate_ms = copter.get_pilot_desired_climb_rate_ms();

    // get avoidance adjusted climb rate
    target_climb_rate_ms = copter.mode_autotune.get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

    return target_climb_rate_ms;
}

/*
  get stick roll, pitch and yaw rate
 */
void AutoTune::get_pilot_desired_rp_yrate_rad(float &des_roll_rad, float &des_pitch_rad, float &des_yaw_rate_rads)
{
    copter.mode_autotune.get_pilot_desired_lean_angles_rad(des_roll_rad, des_pitch_rad, attitude_control->lean_angle_max_rad(),
                                                       copter.attitude_control->get_althold_lean_angle_max_rad());
    des_yaw_rate_rads = copter.mode_autotune.get_pilot_desired_yaw_rate_rads();
}

/*
  setup z controller velocity and accel limits
 */
void AutoTune::init_z_limits()
{
    // set vertical speed and acceleration limits
    copter.pos_control->D_set_max_speed_accel_m(copter.flightmode->get_pilot_speed_dn_ms(), copter.flightmode->get_pilot_speed_up_ms(), copter.flightmode->get_pilot_accel_D_mss());
    copter.pos_control->D_set_correction_speed_accel_m(copter.flightmode->get_pilot_speed_dn_ms(), copter.flightmode->get_pilot_speed_up_ms(), copter.flightmode->get_pilot_accel_D_mss());
}

#if HAL_LOGGING_ENABLED
void AutoTune::log_pids()
{
    copter.logger.Write_PID(LOG_PIDR_MSG, copter.attitude_control->get_rate_roll_pid().get_pid_info());
    copter.logger.Write_PID(LOG_PIDP_MSG, copter.attitude_control->get_rate_pitch_pid().get_pid_info());
    copter.logger.Write_PID(LOG_PIDY_MSG, copter.attitude_control->get_rate_yaw_pid().get_pid_info());
}
#endif

/*
  check if we have a good position estimate
 */
bool AutoTune::position_ok()
{
    return copter.position_ok();
}

/*
  initialise autotune mode
*/
/*
  returns true if autotune may be started now
*/
bool ModeAutoTune::_enter_checks(char *failure_msg, uint8_t failure_msg_len) const
{
    // only allow AutoTune from some flight modes, for example Stabilize, AltHold,  PosHold or Loiter modes
    if (!copter.flightmode->allows_autotune()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "not allowed from %s", copter.flightmode->name());
        return false;
    }

    // ensure throttle is above zero
    if (copter.ap.throttle_zero) {
        hal.util->snprintf(failure_msg, failure_msg_len, "throttle is zero");
        return false;
    }

    // ensure we are flying
    if (!copter.ap.auto_armed || copter.ap.land_complete) {
        hal.util->snprintf(failure_msg, failure_msg_len, "must be flying");
        return false;
    }

    return true;
}

/*
  initialise autotune mode
*/
void ModeAutoTune::enter()
{
    // may be entered while disarmed, in which case it does nothing
    // and the pre-arm checks stop arming
    entered_disarmed = !motors->armed();
    if (entered_disarmed) {
        return;
    }
    if (!autotune.init()) {
        // this should never happen because _enter_checks requires the
        // vehicle to be armed, which is all AutoTune::init checks
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    }
}

/*
  autotune can only be started in flight
*/
bool ModeAutoTune::_pre_arm_checks(char *failure_msg, uint8_t failure_msg_len) const
{
    hal.util->snprintf(failure_msg, failure_msg_len, "must be flying");
    return false;
}

void ModeAutoTune::run()
{
    if (entered_disarmed) {
        make_safe_ground_handling();
        return;
    }
    autotune.run();
}

void ModeAutoTune::exit()
{
    // autotune was never started if we entered while disarmed, so
    // there are no original gains to restore
    if (entered_disarmed) {
        return;
    }
    autotune.stop();
}

#endif  // AUTOTUNE_ENABLED
