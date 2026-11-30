#include "Copter.h"

#include "RC_Channel_Copter.h"


// defining these two macros and including the RC_Channels_VarInfo header defines the parameter information common to all vehicle types
#define RC_CHANNELS_SUBCLASS RC_Channels_Copter
#define RC_CHANNEL_SUBCLASS RC_Channel_Copter

#include <RC_Channel/RC_Channels_VarInfo.h>

int8_t RC_Channels_Copter::flight_mode_channel_number() const
{
    return copter.g.flight_mode_chan.get();
}

void RC_Channel_Copter::mode_switch_changed(modeswitch_pos_t new_pos)
{
    if (new_pos < 0 || (uint8_t)new_pos >= ARRAY_SIZE(copter.g.flight_modes)) {
        // should not have been called
        return;
    }

    if (!copter.set_mode((Mode::Number)copter.g.flight_modes[new_pos].get(), ModeReason::RC_COMMAND)) {
        return;
    }

    if (!rc().find_channel_for_option(AP_AuxFunc::Function::SIMPLE_MODE) &&
        !rc().find_channel_for_option(AP_AuxFunc::Function::SUPERSIMPLE_MODE)) {
        // if none of the Aux Switches are set to Simple or Super Simple Mode then
        // set Simple Mode using stored parameters from EEPROM
        if (BIT_IS_SET(copter.g.super_simple, new_pos)) {
            copter.set_simple_mode(Copter::SimpleMode::SUPERSIMPLE);
        } else {
            copter.set_simple_mode(BIT_IS_SET(copter.g.simple_modes, new_pos) ? Copter::SimpleMode::SIMPLE : Copter::SimpleMode::NONE);
        }
    }
}

bool RC_Channels_Copter::in_rc_failsafe() const
{
    return copter.failsafe.radio;
}

bool RC_Channels_Copter::has_valid_input() const
{
    if (in_rc_failsafe()) {
        return false;
    }
    if (copter.failsafe.radio_counter != 0) {
        return false;
    }
    return RC_Channels::has_valid_input();
}

// returns true if throttle arming checks should be run
bool RC_Channels_Copter::arming_check_throttle() const {
    if ((copter.g.throttle_behavior & THR_BEHAVE_FEEDBACK_FROM_MID_STICK) != 0) {
        // center sprung throttle configured, dont run AP_Arming check
        // Copter already checks this case in its own arming checks
        return false;
    }
    return RC_Channels::arming_check_throttle();
}

RC_Channel * RC_Channels_Copter::get_arming_channel(void) const
{
    return copter.channel_yaw;
}

// save_trim - adds roll and pitch trims from the radio to ahrs
void Copter::AHRSTrimming::save_trim()
{
    float roll_trim_rad = 0.0;
    float pitch_trim_rad = 0.0;

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    if (running) {
        running = false;
    } else {
#endif

    // get roll and pitch trim adjustment
    copter.flightmode->get_pilot_desired_lean_angles_rad(roll_trim_rad, pitch_trim_rad, copter.attitude_control->lean_angle_max_rad(), copter.attitude_control->get_althold_lean_angle_max_rad());

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    }
#endif

    // save roll and pitch trim
    AP::ahrs().add_trim(roll_trim_rad, pitch_trim_rad);
    LOGGER_WRITE_EVENT(LogEvent::SAVE_TRIM);
    copter.gcs().send_text(MAV_SEVERITY_INFO, "Trim saved");
}

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED

void Copter::AHRSTrimming::auto_start()
{
    if (!copter.flightmode->allows_auto_trim()) {
        copter.gcs().send_text(MAV_SEVERITY_INFO, "AutoTrim not allowed in this mode");
        return;
    }
    copter.gcs().send_text(MAV_SEVERITY_INFO, "AutoTrim running");
    // flash the leds
    AP_Notify::flags.save_trim = true;
    running = true;
}

void Copter::AHRSTrimming::auto_stop()
{
    if (running) {
        AP_Notify::flags.save_trim = false;
        save_trim();
    }
}

void Copter::AHRSTrimming::auto_cancel()
{
    running = false;
    AP_Notify::flags.save_trim = false;
    copter.gcs().send_text(MAV_SEVERITY_INFO, "AutoTrim cancelled");
    // restore original trims
}

// auto_run - slightly adjusts the ahrs.roll_trim and ahrs.pitch_trim towards the current stick positions
// meant to be called continuously while the pilot attempts to keep the copter level
void Copter::AHRSTrimming::auto_run()
{
    if (!running) {
        return;
    }

    // only trim in certain modes:
    if (!copter.flightmode->allows_auto_trim()) {
        auto_cancel();
        return;
    }

    // must be started and stopped mid-air:
    if (copter.ap.land_complete_maybe) {
        copter.gcs().send_text(MAV_SEVERITY_WARNING,"Must be flying to use AUTOTRIM");
        auto_cancel();
        return;
    }
    // calculate roll trim adjustment, divisor set subjectively to give same "feel" as previous RC input method
    float roll_trim_adjustment_rad = copter.attitude_control->get_att_target_euler_rad().x / 20.0f;

    // calculate pitch trim adjustment, divisor set subjectively to give same "feel" as previous RC input method
    float pitch_trim_adjustment_rad = copter.attitude_control->get_att_target_euler_rad().y / 20.0f;

    // add trim to ahrs object, but do not save to permanent storage:
    AP::ahrs().add_trim(roll_trim_adjustment_rad, pitch_trim_adjustment_rad, false);
}

#endif  // AP_COPTER_AHRS_AUTO_TRIM_ENABLED
