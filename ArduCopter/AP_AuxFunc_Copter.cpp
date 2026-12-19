#include "Copter.h"

#include "AP_AuxFunc_Copter.h"

// init_aux_switch_function - initialize aux functions
void AP_AuxFunc_Copter::init_function(const Function ch_option, const SwitchPos ch_flag, const uint16_t source_index)
{
    // init channel options
    switch(ch_option) {
    // the following functions do not need to be initialised:
    case Function::ALTHOLD:
    case Function::AUTO:
    case Function::AUTOTUNE_MODE:
    case Function::AUTOTUNE_TEST_GAINS:
    case Function::BRAKE:
    case Function::CIRCLE:
    case Function::DRIFT:
    case Function::FLIP:
    case Function::FLOWHOLD:
    case Function::FOLLOW:
    case Function::GUIDED:
    case Function::LAND:
    case Function::LOITER:
#if HAL_PARACHUTE_ENABLED
    case Function::PARACHUTE_RELEASE:
#endif
    case Function::POSHOLD:
    case Function::RESETTOARMEDYAW:
    case Function::RTL:
    case Function::SAVE_TRIM:
#if MODE_AUTO_ENABLED
    case Function::SAVE_WP:
#endif  // MODE_AUTO_ENABLED
    case Function::SMART_RTL:
    case Function::STABILIZE:
    case Function::THROW:
    case Function::USER_FUNC1:
    case Function::USER_FUNC2:
    case Function::USER_FUNC3:
#if AP_WINCH_ENABLED
    case Function::WINCH_CONTROL:
#endif
    case Function::ZIGZAG:
    case Function::ZIGZAG_Auto:
    case Function::ZIGZAG_SaveWP:
    case Function::ACRO:
#if MODE_AUTO_ENABLED
    case Function::AUTO_RTL:
#endif  // MODE_AUTO_ENABLED
    case Function::TURTLE:
    case Function::SIMPLE_HEADING_RESET:
    case Function::ARMDISARM_AIRMODE:
    case Function::TURBINE_START:
    case Function::FLIGHTMODE_PAUSE:
#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    case Function::AHRS_AUTO_TRIM:
#endif
        break;
    case Function::ACRO_TRAINER:
    case Function::ATTCON_ACCEL_LIM:
    case Function::ATTCON_FEEDFWD:
    case Function::INVERTED:
    case Function::MOTOR_INTERLOCK:
#if HAL_PARACHUTE_ENABLED
    case Function::PARACHUTE_3POS:      // we trust the vehicle will be disarmed so even if switch is in release position the chute will not release
    case Function::PARACHUTE_ENABLE:
#endif
    case Function::PRECISION_LOITER:
#if AP_RANGEFINDER_ENABLED
    case Function::RANGEFINDER:
#endif
    case Function::SIMPLE_MODE:
    case Function::STANDBY:
    case Function::SUPERSIMPLE_MODE:
    case Function::SURFACE_TRACKING:
#if AP_WINCH_ENABLED
    case Function::WINCH_ENABLE:
#endif
    case Function::AIRMODE:
    case Function::FORCEFLYING:
    case Function::CUSTOM_CONTROLLER:
    case Function::WEATHER_VANE_ENABLE:
#if AP_RC_TRANSMITTER_TUNING_ENABLED
    case Function::TRANSMITTER_TUNING:
    case Function::TRANSMITTER_TUNING2:
        run_function(ch_option, ch_flag, Trigger::Source::INIT, source_index);
        break;
#endif  // AP_RC_TRANSMITTER_TUNING_ENABLED
    default:
        AP_AuxFunc::init_function(ch_option, ch_flag, source_index);
        break;
    }
}

// do_function_change_mode - change mode based on an aux switch
// being moved
void AP_AuxFunc_Copter::do_function_change_mode(const Mode::Number mode,
                                                const SwitchPos ch_flag)
{
    switch(ch_flag) {
    case SwitchPos::HIGH: {
        // engage mode (if not possible we remain in current flight mode)
        copter.set_mode(mode, ModeReason::AUX_FUNCTION);
        break;
    }
    default:
        // return to flight mode switch's flight mode if we are currently
        // in this mode
        if (copter.flightmode->mode_number() == mode) {
            rc().reset_mode_switch();
        }
    }
}

// do_function - implement the function invoked by auxiliary switches
bool AP_AuxFunc_Copter::do_function(const Trigger &trigger)
{
    const Function &ch_option = trigger.func;
    const SwitchPos &ch_flag = trigger.pos;

    switch(ch_option) {
        case Function::FLIP:
            if (ch_flag == SwitchPos::HIGH) {
                copter.set_mode(Mode::Number::FLIP, ModeReason::AUX_FUNCTION);
            } else {
#if MODE_FLIP_ENABLED
                copter.mode_flip.abandon_flip();
#endif
            }
            break;

        case Function::SIMPLE_MODE:
            // low = simple mode off, middle or high position turns simple mode on
            copter.set_simple_mode((ch_flag == SwitchPos::LOW) ? Copter::SimpleMode::NONE : Copter::SimpleMode::SIMPLE);
            break;

        case Function::SUPERSIMPLE_MODE: {
            Copter::SimpleMode newmode = Copter::SimpleMode::NONE;
            switch (ch_flag) {
            case SwitchPos::LOW:
                break;
            case SwitchPos::MIDDLE:
                newmode = Copter::SimpleMode::SIMPLE;
                break;
            case SwitchPos::HIGH:
                newmode = Copter::SimpleMode::SUPERSIMPLE;
                break;
            }
            copter.set_simple_mode(newmode);
            break;
        }

#if MODE_RTL_ENABLED
        case Function::RTL:
            do_function_change_mode(Mode::Number::RTL, ch_flag);
            break;
#endif

        case Function::SAVE_TRIM:
            if ((ch_flag == SwitchPos::HIGH) &&
                (copter.flightmode->allows_save_trim()) &&
                (copter.channel_throttle->get_control_in() == 0)) {
                copter.ahrs_trimming.save_trim();
            }
            break;

#if MODE_AUTO_ENABLED
        case Function::SAVE_WP:
            // save waypoint when switch is brought high
            if (ch_flag == SwitchPos::HIGH) {

                // do not allow saving new waypoints while we're in auto or disarmed
                if (copter.flightmode == &copter.mode_auto || !copter.motors->armed()) {
                    break;
                }

                // do not allow saving the first waypoint with zero throttle
                if (!copter.mode_auto.mission.present() && (copter.channel_throttle->get_control_in() == 0)) {
                    break;
                }

                // create new mission command
                AP_Mission::Mission_Command cmd  = {};

                // if the mission is empty save a takeoff command
                if (!copter.mode_auto.mission.present()) {
                    // set our location ID to 16, MAV_CMD_NAV_WAYPOINT
                    cmd.id = MAV_CMD_NAV_TAKEOFF;
                    cmd.content.location.alt = MAX(copter.current_loc.alt,100);

                    // use the current altitude for the target alt for takeoff.
                    // only altitude will matter to the AP mission script for takeoff.
                    if (copter.mode_auto.mission.add_cmd(cmd)) {
                        // log event
                        LOGGER_WRITE_EVENT(LogEvent::SAVEWP_ADD_WP);
                    }
                }

                // set new waypoint to current location
                cmd.content.location = copter.current_loc;

                // if throttle is above zero, create waypoint command
                if (copter.channel_throttle->get_control_in() > 0) {
                    cmd.id = MAV_CMD_NAV_WAYPOINT;
                } else {
                    // with zero throttle, create LAND command
                    cmd.id = MAV_CMD_NAV_LAND;
                }

                // save command
                if (copter.mode_auto.mission.add_cmd(cmd)) {
                    // log event
                    LOGGER_WRITE_EVENT(LogEvent::SAVEWP_ADD_WP);
                }
            }
            break;

        case Function::AUTO:
            do_function_change_mode(Mode::Number::AUTO, ch_flag);
            break;
#endif

#if AP_RANGEFINDER_ENABLED
        case Function::RANGEFINDER:
            // enable or disable the rangefinder
            if ((ch_flag == SwitchPos::HIGH) &&
                copter.rangefinder.has_orientation(ROTATION_PITCH_270)) {
                copter.rangefinder_state.enabled = true;
            } else {
                copter.rangefinder_state.enabled = false;
            }
            break;
#endif // AP_RANGEFINDER_ENABLED

#if MODE_ACRO_ENABLED
        case Function::ACRO_TRAINER:
            switch(ch_flag) {
                case SwitchPos::LOW:
                    copter.g.acro_trainer.set((uint8_t)ModeAcro::Trainer::OFF);
                    LOGGER_WRITE_EVENT(LogEvent::ACRO_TRAINER_OFF);
                    break;
                case SwitchPos::MIDDLE:
                    copter.g.acro_trainer.set((uint8_t)ModeAcro::Trainer::LEVELING);
                    LOGGER_WRITE_EVENT(LogEvent::ACRO_TRAINER_LEVELING);
                    break;
                case SwitchPos::HIGH:
                    copter.g.acro_trainer.set((uint8_t)ModeAcro::Trainer::LIMITED);
                    LOGGER_WRITE_EVENT(LogEvent::ACRO_TRAINER_LIMITED);
                    break;
            }
            break;
#endif

#if AUTOTUNE_ENABLED
        case Function::AUTOTUNE_MODE:
            do_function_change_mode(Mode::Number::AUTOTUNE, ch_flag);
            break;
        case Function::AUTOTUNE_TEST_GAINS:
            copter.mode_autotune.autotune.do_aux_function(ch_flag);
            break;
#endif

        case Function::LAND:
            do_function_change_mode(Mode::Number::LAND, ch_flag);
            break;

        case Function::GUIDED:
            do_function_change_mode(Mode::Number::GUIDED, ch_flag);
            break;

        case Function::LOITER:
            do_function_change_mode(Mode::Number::LOITER, ch_flag);
            break;

        case Function::FOLLOW:
            do_function_change_mode(Mode::Number::FOLLOW, ch_flag);
            break;

#if HAL_PARACHUTE_ENABLED
        case Function::PARACHUTE_ENABLE:
            // Parachute enable/disable
            copter.parachute.enabled(ch_flag == SwitchPos::HIGH);
            break;

        case Function::PARACHUTE_RELEASE:
            if (ch_flag == SwitchPos::HIGH) {
                copter.parachute_manual_release();
            }
            break;

        case Function::PARACHUTE_3POS:
            // Parachute disable, enable, release with 3 position switch
            switch (ch_flag) {
                case SwitchPos::LOW:
                    copter.parachute.enabled(false);
                    break;
                case SwitchPos::MIDDLE:
                    copter.parachute.enabled(true);
                    break;
                case SwitchPos::HIGH:
                    copter.parachute.enabled(true);
                    copter.parachute_manual_release();
                    break;
            }
            break;
#endif  // HAL_PARACHUTE_ENABLED

        case Function::ATTCON_FEEDFWD:
            // enable or disable feed forward
            copter.attitude_control->bf_feedforward(ch_flag == SwitchPos::HIGH);
            break;

        case Function::ATTCON_ACCEL_LIM:
            // enable or disable accel limiting by restoring defaults
            copter.attitude_control->accel_limiting(ch_flag == SwitchPos::HIGH);
            break;

        case Function::MOTOR_INTERLOCK:
#if FRAME_CONFIG == HELI_FRAME
            // The interlock logic for ROTOR_CONTROL_MODE_PASSTHROUGH is handled
            // in heli_update_rotor_speed_targets.  Otherwise turn on when above low.
            if (copter.motors->get_rsc_mode() != ROTOR_CONTROL_MODE_PASSTHROUGH) {
                copter.ap.motor_interlock_switch = (ch_flag == SwitchPos::HIGH || ch_flag == SwitchPos::MIDDLE);
            }
#else
            copter.ap.motor_interlock_switch = (ch_flag == SwitchPos::HIGH || ch_flag == SwitchPos::MIDDLE);
#endif
            break;

#if FRAME_CONFIG == HELI_FRAME
        case Function::TURBINE_START:
           switch (ch_flag) {
                case SwitchPos::HIGH:
                    copter.motors->set_turb_start(true);
                    break;
                case SwitchPos::MIDDLE:
                    // nothing
                    break;
                case SwitchPos::LOW:
                    copter.motors->set_turb_start(false);
                    break;
           }
           break;
#endif

#if MODE_BRAKE_ENABLED
        case Function::BRAKE:
            do_function_change_mode(Mode::Number::BRAKE, ch_flag);
            break;
#endif

#if MODE_THROW_ENABLED
        case Function::THROW:
            do_function_change_mode(Mode::Number::THROW, ch_flag);
            break;
#endif

#if AC_PRECLAND_ENABLED && MODE_LOITER_ENABLED
        case Function::PRECISION_LOITER:
            switch (ch_flag) {
                case SwitchPos::HIGH:
                    copter.mode_loiter.set_precision_loiter_enabled(true);
                    break;
                case SwitchPos::MIDDLE:
                    // nothing
                    break;
                case SwitchPos::LOW:
                    copter.mode_loiter.set_precision_loiter_enabled(false);
                    break;
            }
            break;
#endif

#if MODE_SMARTRTL_ENABLED
        case Function::SMART_RTL:
            do_function_change_mode(Mode::Number::SMART_RTL, ch_flag);
            break;
#endif

#if FRAME_CONFIG == HELI_FRAME
        case Function::INVERTED:
            switch (ch_flag) {
            case SwitchPos::HIGH:
                if (copter.flightmode->allows_inverted()) {
                    copter.attitude_control->set_inverted_flight(true);
                } else {
                    gcs().send_text(MAV_SEVERITY_WARNING, "Inverted flight not available in %s mode", copter.flightmode->name());
                }
                break;
            case SwitchPos::MIDDLE:
                // nothing
                break;
            case SwitchPos::LOW:
                copter.attitude_control->set_inverted_flight(false);
                break;
            }
            break;
#endif

#if AP_WINCH_ENABLED
        case Function::WINCH_ENABLE:
            switch (ch_flag) {
                case SwitchPos::HIGH:
                    // high switch position stops winch using rate control
                    copter.g2.winch.set_desired_rate(0.0f);
                    break;
                case SwitchPos::MIDDLE:
                case SwitchPos::LOW:
                    // all other position relax winch
                    copter.g2.winch.relax();
                    break;
                }
            break;

        case Function::WINCH_CONTROL:
            // do nothing, used to control the rate of the winch and is processed within AP_Winch
            break;
#endif  // AP_WINCH_ENABLED

#ifdef USERHOOK_AUXSWITCH
        case Function::USER_FUNC1:
            copter.userhook_auxSwitch1(ch_flag);
            break;

        case Function::USER_FUNC2:
            copter.userhook_auxSwitch2(ch_flag);
            break;

        case Function::USER_FUNC3:
            copter.userhook_auxSwitch3(ch_flag);
            break;
#endif

#if MODE_ZIGZAG_ENABLED
        case Function::ZIGZAG:
            do_function_change_mode(Mode::Number::ZIGZAG, ch_flag);
            break;

        case Function::ZIGZAG_SaveWP:
            if (copter.flightmode == &copter.mode_zigzag) {
                // initialize zigzag auto
                copter.mode_zigzag.init_auto();
                switch (ch_flag) {
                    case SwitchPos::LOW:
                        copter.mode_zigzag.save_or_move_to_destination(ModeZigZag::Destination::A);
                        break;
                    case SwitchPos::MIDDLE:
                        copter.mode_zigzag.return_to_manual_control(false);
                        break;
                    case SwitchPos::HIGH:
                        copter.mode_zigzag.save_or_move_to_destination(ModeZigZag::Destination::B);
                        break;
                }
            }
            break;
#endif

        case Function::STABILIZE:
            do_function_change_mode(Mode::Number::STABILIZE, ch_flag);
            break;

#if MODE_POSHOLD_ENABLED
        case Function::POSHOLD:
            do_function_change_mode(Mode::Number::POSHOLD, ch_flag);
            break;
#endif

#if MODE_ALTHOLD_ENABLED
        case Function::ALTHOLD:
            do_function_change_mode(Mode::Number::ALT_HOLD, ch_flag);
            break;
#endif

#if MODE_ACRO_ENABLED
        case Function::ACRO:
            do_function_change_mode(Mode::Number::ACRO, ch_flag);
            break;
#endif

#if MODE_FLOWHOLD_ENABLED
        case Function::FLOWHOLD:
            do_function_change_mode(Mode::Number::FLOWHOLD, ch_flag);
            break;
#endif

#if MODE_CIRCLE_ENABLED
        case Function::CIRCLE:
            do_function_change_mode(Mode::Number::CIRCLE, ch_flag);
            break;
#endif

#if MODE_DRIFT_ENABLED
        case Function::DRIFT:
            do_function_change_mode(Mode::Number::DRIFT, ch_flag);
            break;
#endif

        case Function::STANDBY: {
            switch (ch_flag) {
                case SwitchPos::HIGH:
                    copter.standby_active = true;
                    LOGGER_WRITE_EVENT(LogEvent::STANDBY_ENABLE);
                    gcs().send_text(MAV_SEVERITY_INFO, "Stand By Enabled");
                    break;
                default:
                    copter.standby_active = false;
                    LOGGER_WRITE_EVENT(LogEvent::STANDBY_DISABLE);
                    gcs().send_text(MAV_SEVERITY_INFO, "Stand By Disabled");
                    break;
                }
            break;
        }

#if AP_RANGEFINDER_ENABLED
        case Function::SURFACE_TRACKING:
            switch (ch_flag) {
            case SwitchPos::LOW:
                copter.surface_tracking.set_surface(Copter::SurfaceTracking::Surface::GROUND);
                break;
            case SwitchPos::MIDDLE:
                copter.surface_tracking.set_surface(Copter::SurfaceTracking::Surface::NONE);
                break;
            case SwitchPos::HIGH:
                copter.surface_tracking.set_surface(Copter::SurfaceTracking::Surface::CEILING);
                break;
            }
            break;
#endif

        case Function::FLIGHTMODE_PAUSE:
            switch (ch_flag) {
                case SwitchPos::HIGH:
                    if (!copter.flightmode->pause()) {
                        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Flight Mode Pause failed");
                    }
                    break;
                case SwitchPos::MIDDLE:
                    break;
                case SwitchPos::LOW:
                    copter.flightmode->resume();
                    break;
            }
            break;

#if MODE_ZIGZAG_ENABLED
        case Function::ZIGZAG_Auto:
            if (copter.flightmode == &copter.mode_zigzag) {
                switch (ch_flag) {
                case SwitchPos::HIGH:
                    copter.mode_zigzag.run_auto();
                    break;
                default:
                    copter.mode_zigzag.suspend_auto();
                    break;
                }
            }
            break;
#endif

        case Function::AIRMODE:
            do_function_change_air_mode(ch_flag);
#if MODE_ACRO_ENABLED && FRAME_CONFIG != HELI_FRAME
            copter.mode_acro.air_mode_aux_changed();
#endif
            break;

        case Function::FORCEFLYING:
            do_function_change_force_flying(ch_flag);
            break;

#if MODE_AUTO_ENABLED
        case Function::AUTO_RTL:
            do_function_change_mode(Mode::Number::AUTO_RTL, ch_flag);
            break;
#endif

#if MODE_TURTLE_ENABLED
        case Function::TURTLE:
            do_function_change_mode(Mode::Number::TURTLE, ch_flag);
            break;
#endif

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
        case Function::AHRS_AUTO_TRIM:
            do_function_ahrs_auto_trim(ch_flag);
            break;
#endif  // AP_COPTER_AHRS_AUTO_TRIM_ENABLED

        case Function::SIMPLE_HEADING_RESET:
            if (ch_flag == SwitchPos::HIGH) {
                copter.init_simple_bearing();
                gcs().send_text(MAV_SEVERITY_INFO, "Simple heading reset");
            }
            break;

        case Function::ARMDISARM_AIRMODE:
            AP_AuxFunc::do_function_armdisarm(ch_flag);
            if (copter.arming.is_armed()) {
                copter.ap.armed_with_airmode_switch = true;
            }
            break;

#if AC_CUSTOMCONTROL_MULTI_ENABLED
        case Function::CUSTOM_CONTROLLER:
            copter.custom_control.set_custom_controller(ch_flag == SwitchPos::HIGH);
            break;
#endif

#if WEATHERVANE_ENABLED
    case Function::WEATHER_VANE_ENABLE: {
        switch (ch_flag) {
            case SwitchPos::HIGH:
                copter.g2.weathervane.allow_weathervaning(true);
                break;
            case SwitchPos::MIDDLE:
                break;
            case SwitchPos::LOW:
                copter.g2.weathervane.allow_weathervaning(false);
                break;
        }
        break;
    }
#endif
#if AP_RC_TRANSMITTER_TUNING_ENABLED
    case Function::TRANSMITTER_TUNING:
    case Function::TRANSMITTER_TUNING2:
        // do nothing, used in tuning.cpp for transmitter based tuning
        break;
#endif  // AP_RC_TRANSMITTER_TUNING_ENABLED

    default:
        return AP_AuxFunc::do_function(trigger);
    }
    return true;
}

// change air-mode status
void AP_AuxFunc_Copter::do_function_change_air_mode(const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        copter.air_mode = AirMode::AIRMODE_ENABLED;
        break;
    case SwitchPos::MIDDLE:
        break;
    case SwitchPos::LOW:
        copter.air_mode = AirMode::AIRMODE_DISABLED;
        break;
    }
}

// change force flying status
void AP_AuxFunc_Copter::do_function_change_force_flying(const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        copter.force_flying = true;
        break;
    case SwitchPos::MIDDLE:
        break;
    case SwitchPos::LOW:
        copter.force_flying = false;
        break;
    }
}

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
// start/stop ahrs auto trim
void AP_AuxFunc_Copter::do_function_ahrs_auto_trim(const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH:
        copter.ahrs_trimming.auto_start();
        break;
    case SwitchPos::MIDDLE:
        break;
    case SwitchPos::LOW:
        copter.ahrs_trimming.auto_stop();
        break;
    }
}
#endif  // AP_COPTER_AHRS_AUTO_TRIM_ENABLED
