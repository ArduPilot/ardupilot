#include "Copter.h"

#if MODE_GUIDED_ENABLED && AP_EXTERNAL_BINDING_ENABLED
// constructor registers custom number and names
ModeGuidedCustom::ModeGuidedCustom(const Number _number, const char* _full_name, const char* _short_name):
    number(_number),
    full_name(_full_name),
    short_name(_short_name)
{
}

// _pre_arm_checks - a script blocking entry also blocks arming
bool ModeGuidedCustom::_pre_arm_checks(char *failure_msg, uint8_t failure_msg_len) const
{
    if (!state.allow_entry) {
        hal.util->snprintf(failure_msg, failure_msg_len, "blocked by script");
        return false;
    }
    return ModeGuided::_pre_arm_checks(failure_msg, failure_msg_len);
}

// _enter_checks - a script may block entry to its custom mode
bool ModeGuidedCustom::_enter_checks(char *failure_msg, uint8_t failure_msg_len) const
{
    if (!state.allow_entry) {
        hal.util->snprintf(failure_msg, failure_msg_len, "blocked by script");
        return false;
    }

    // Guided entry checks must also pass
    return ModeGuided::_enter_checks(failure_msg, failure_msg_len);
}

#endif
