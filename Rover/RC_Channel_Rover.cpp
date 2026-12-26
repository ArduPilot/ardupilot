#include "Rover.h"

#include "RC_Channel_Rover.h"

// defining these two macros and including the RC_Channels_VarInfo
// header defines the parameter information common to all vehicle
// types
#define RC_CHANNELS_SUBCLASS RC_Channels_Rover
#define RC_CHANNEL_SUBCLASS RC_Channel_Rover

#include <RC_Channel/RC_Channels_VarInfo.h>

int8_t RC_Channels_Rover::flight_mode_channel_number() const
{
    return rover.g.mode_channel;
}

void RC_Channel_Rover::mode_switch_changed(modeswitch_pos_t new_pos)
{
    if (new_pos < 0 || (uint8_t)new_pos >= ARRAY_SIZE(rover.g.modes)) {
        // should not have been called
        return;
    }

    rover.set_mode((Mode::Number)rover.g.modes[new_pos].get(), ModeReason::RC_COMMAND);
}

bool RC_Channels_Rover::in_rc_failsafe() const
{
    return rover.failsafe.bits & FAILSAFE_EVENT_THROTTLE;
}

bool RC_Channels_Rover::has_valid_input() const
{
    if (in_rc_failsafe()) {
        return false;
    }
    return RC_Channels::has_valid_input();
}

RC_Channel * RC_Channels_Rover::get_arming_channel(void) const
{
    return rover.channel_steer;
}

bool RC_Channels_Rover::has_pilot_input_for_override_clear()
{
    if (channel_outside_trim_dz(get_roll_channel())) {  // steering
        return true;
    }
    // throttle may be non-centered (e.g. forward-only), so use movement-since-override-start
    if (throttle_moved_since_override_start()) {
        return true;
    }
    if (rover.g2.motors.is_omni() && channel_outside_trim_dz(get_lateral_channel())) {
        return true;
    }
    return false;
}
