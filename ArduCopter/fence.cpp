#include "Copter.h"

// Code to integrate AC_Fence library with main ArduCopter code

#if AP_FENCE_ENABLED

#if AP_FENCE_BREACH_ACTIONS_ENABLED
// the MAVLink MAV_FENCE_ACTIONs a fence area may carry
void Copter::fence_init()
{
    // not DESCEND: Land uses its position estimate when it has one
    uint16_t supported = (1U << MAV_FENCE_ACTION_REPORT) |
                         (1U << MAV_FENCE_ACTION_RTL) |
                         (1U << MAV_FENCE_ACTION_LAND);
#if MODE_BRAKE_ENABLED
    supported |= 1U << MAV_FENCE_ACTION_HOLD;
#endif  // MODE_BRAKE_ENABLED
#if MODE_SMARTRTL_ENABLED
    supported |= 1U << MAV_FENCE_ACTION_BREADCRUMB_RETURN;
#endif  // MODE_SMARTRTL_ENABLED
    fence.set_supported_breach_actions(supported);
}

// try one MAVLink MAV_FENCE_ACTION, returning true if it was taken
bool Copter::fence_take_action(uint8_t action)
{
    switch (action) {
    case MAV_FENCE_ACTION_REPORT:
        return true;
    case MAV_FENCE_ACTION_HOLD:
        return set_mode(Mode::Number::BRAKE, ModeReason::FENCE_BREACHED);
    case MAV_FENCE_ACTION_BREADCRUMB_RETURN:
        return set_mode(Mode::Number::SMART_RTL, ModeReason::FENCE_BREACHED);
    case MAV_FENCE_ACTION_RTL:
        return set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED);
    case MAV_FENCE_ACTION_LAND:
        return set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
    default:
        return false;
    }
}
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED

// try the breach actions of the fence breached, in order.  Returns
// false if none was taken, so that FENCE_ACTION's should be.
bool Copter::fence_take_breach_actions()
{
#if AP_FENCE_BREACH_ACTIONS_ENABLED
    const uint8_t *actions = fence.get_breach_actions();
    for (uint8_t i=0; i<AC_POLYFENCE_NUM_BREACH_ACTIONS; i++) {
        if (actions[i] == MAV_FENCE_ACTION_DEFAULT) {
            break;
        }
        if (fence_take_action(actions[i])) {
            return true;
        }
        if (i == AC_POLYFENCE_NUM_BREACH_ACTIONS-1 || actions[i+1] == MAV_FENCE_ACTION_DEFAULT) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence actions failed, using FENCE_ACTION");
        }
    }
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    return false;
}

// async fence checking io callback at 1Khz
void Copter::fence_checks_async()
{
    const uint32_t now = AP_HAL::millis();

    if (!AP_HAL::timeout_expired(fence_breaches.last_check_ms, now, 40U)) { // 25Hz update rate
        return;
    }

    if (fence_breaches.have_updates) {
        return; // wait for the main loop to pick up the new breaches before checking again
    }

    fence_breaches.last_check_ms = now;
    const uint8_t orig_breaches = fence.get_breaches();
    bool is_landing_or_landed = flightmode->is_landing() || ap.land_complete  || !motors->armed();

    // check for new breaches; new_breaches is bitmask of fence types breached
    fence_breaches.new_breaches = fence.check(is_landing_or_landed);

    if (!fence_breaches.new_breaches && orig_breaches && fence.get_breaches() == 0) {
        if (!copter.ap.land_complete) {
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Fence breach cleared");
        }
        // record clearing of breach
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode::ERROR_RESOLVED);
    }
    fence_breaches.have_updates = true; // new breach status latched so main loop will now pick it up
}

// fence_check - ask fence library to check for breaches and initiate the response
// called at 25hz
void Copter::fence_check()
{
    // only take action if there is a new breach
    if (!fence_breaches.have_updates) {
        return;
    }

    // we still don't do anything when disarmed, but we do check for fence breaches.
    // fence pre-arm check actually checks if any fence has been breached 
    // that's not ever going to be true if we don't call check on AP_Fence while disarmed.
    if (!motors->armed()) {
        fence_breaches.have_updates = false; // fence checking can now be processed again
        return;
    }

    if (fence_breaches.new_breaches) {

        if (!copter.ap.land_complete) {
            fence.print_fence_message("breached", fence_breaches.new_breaches);
        }

        // if the user wants some kind of response and motors are armed
        if (!fence.breach_is_report_only()) {

            // disarm immediately if we think we are on the ground or in a manual flight mode with zero throttle
            // don't disarm if the high-altitude fence has been broken because it's likely the user has pulled their throttle to zero to bring it down
            if (ap.land_complete || (flightmode->has_manual_throttle() && ap.throttle_zero && !failsafe.radio && ((fence.get_breaches() & AC_FENCE_TYPE_ALT_MAX)== 0))){
                arming.disarm(AP_Arming::Method::FENCEBREACH);

            } else {

                // if more than 100m outside the fence just force a land
                if (fence.get_breach_distance(fence_breaches.new_breaches) > AC_FENCE_GIVE_UP_DISTANCE) {
                    set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                } else if (!fence_take_breach_actions()) {
                    switch (fence.get_action()) {
                    case AC_Fence::Action::REPORT_ONLY:
                        // the fence's own actions could not be taken
                        break;
                    case AC_Fence::Action::RTL_AND_LAND:
                    default:
                        // switch to RTL, if that fails then Land
                        if (!set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED)) {
                            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                        }
                        break;
                    case AC_Fence::Action::ALWAYS_LAND:
                        // if always land option mode is specified, land
                        set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                        break;
                    case AC_Fence::Action::SMART_RTL:
                        // Try SmartRTL, if that fails, RTL, if that fails Land
                        if (!set_mode(Mode::Number::SMART_RTL, ModeReason::FENCE_BREACHED)) {
                            if (!set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED)) {
                                set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                            }
                        }
                        break;
                    case AC_Fence::Action::BRAKE:
                        // Try Brake, if that fails Land
                        if (!set_mode(Mode::Number::BRAKE, ModeReason::FENCE_BREACHED)) {
                            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                        }
                        break;
                    case AC_Fence::Action::SMART_RTL_OR_LAND:
                        // Try SmartRTL, if that fails, Land
                        if (!set_mode(Mode::Number::SMART_RTL, ModeReason::FENCE_BREACHED)) {
                            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                        }
                        break;
                    case AC_Fence::Action::AUTO_RTL_OR_RTL:
                        // Try Auto RTL, if that fails, RTL, if that fails Land
                        if (!set_mode(Mode::Number::AUTO_RTL, ModeReason::FENCE_BREACHED)) {
                            if (!set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED)) {
                                set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                            }
                        }
                        break;
                    }
                }
            }
        }

        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode(fence_breaches.new_breaches));
    }
    fence_breaches.have_updates = false; // fence checking can now be processed again
}

#endif
