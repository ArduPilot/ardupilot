#include "Blimp.h"

#include "AP_AuxFunc_Blimp.h"

// init_aux_switch_function - initialize aux functions
void AP_AuxFunc_Blimp::init_function(const Function ch_option, const SwitchPos ch_flag, const uint16_t source_index)
{
    // init channel options
    switch (ch_option) {
    // the following functions do not need to be initialised:
    case Function::MANUAL:
        break;
    default:
        AP_AuxFunc::init_function(ch_option, ch_flag, source_index);
        break;
    }
}

// do_function_change_mode - change mode based on an aux switch
// being moved
void AP_AuxFunc_Blimp::do_function_change_mode(const Mode::Number mode,
        const SwitchPos ch_flag)
{
    switch (ch_flag) {
    case SwitchPos::HIGH: {
        // engage mode (if not possible we remain in current flight mode)
        const bool success = blimp.set_mode(mode, ModeReason::AUX_FUNCTION);
        if (blimp.ap.initialised) {
            if (success) {
                AP_Notify::events.user_mode_change = 1;
            } else {
                AP_Notify::events.user_mode_change_failed = 1;
            }
        }
        break;
    }
    default:
        // return to flight mode switch's flight mode if we are currently
        // in this mode
        if (blimp.control_mode == mode) {
            rc().reset_mode_switch();
        }
    }
}

// do_function - implement the function invoked by auxiliary switches
bool AP_AuxFunc_Blimp::do_function(const Trigger &trigger)
{
    const Function &ch_option = trigger.func;
    const SwitchPos &ch_flag = trigger.pos;

    switch (ch_option) {

    case Function::LOITER:
        do_function_change_mode(Mode::Number::LOITER, ch_flag);
        break;

    case Function::MANUAL:
        do_function_change_mode(Mode::Number::MANUAL, ch_flag);
        break;

    default:
        return AP_AuxFunc::do_function(trigger);
    }
    return true;
}
