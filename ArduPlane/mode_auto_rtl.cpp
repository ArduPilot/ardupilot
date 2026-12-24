#include "mode.h"
#include "Plane.h"

bool ModeAutoRTL::_enter()
{
    // the mission has been moved to where it is joined, carry on from there rather than restarting it
    plane.mission.set_force_resume(true);
    if (!ModeAuto::_enter()) {
        plane.mission.set_force_resume(false);
        return false;
    }
    return true;
}

bool ModeAutoRTL::join_before_enter()
{
    // this is also the case when handed back to by a mode which interrupted Auto RTL, such as
    // a short failsafe or avoidance, the return or landing is started again from the closest point
    if (mission_joined) {
        return true;
    }
    if (!can_join()) {
        return false;
    }
    if (join_mission()) {
        return true;
    }
    gcs().send_text(MAV_SEVERITY_WARNING, "Auto RTL: no return path or landing sequence found");
    return false;
}

bool ModeAutoRTL::enter_landing_sequence(ModeReason reason)
{
    if (!can_join() || !plane.mission.jump_to_landing_sequence(plane.current_loc)) {
        return false;
    }
    return enter_joined(reason);
}

bool ModeAutoRTL::enter_return_path(ModeReason reason)
{
    if (!can_join() || !plane.mission.jump_to_closest_mission_leg(plane.current_loc)) {
        return false;
    }
    return enter_joined(reason);
}

bool ModeAutoRTL::enter_return_path_or_landing_sequence(ModeReason reason)
{
    if (!can_join() || !join_mission()) {
        return false;
    }
    return enter_joined(reason);
}

bool ModeAutoRTL::join_mission()
{
    // the return path is preferred, it leads to the landing sequence anyway
    return plane.mission.jump_to_closest_mission_leg(plane.current_loc) ||
           plane.mission.jump_to_landing_sequence(plane.current_loc);
}

bool ModeAutoRTL::can_join() const
{
    if (!plane.have_position) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    // a return or landing does not start with the takeoff GUIDED is waiting for on the ground.
    // Checked before the mission is moved, the entry would only be refused afterwards
    if ((plane.control_mode == &plane.mode_guided) && quadplane.guided_wait_takeoff) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Takeoff waypoint required");
        return false;
    }
#endif
    return true;
}

bool ModeAutoRTL::enter_joined(ModeReason reason)
{
    if (plane.control_mode == this) {
        // already in Auto RTL, the mission has moved and there is no mode change to make.
        // Record why so the reason is logged and checks on it, such as fence recovery, see it
#if AP_FENCE_ENABLED
        // a fence recovery keeps its reason, so that mode changes stay locked out
        const bool keep_reason = plane.in_fence_recovery();
#else
        const bool keep_reason = false;
#endif
        if (!keep_reason && (reason != plane.control_mode_reason)) {
            plane.control_mode_reason = reason;
#if HAL_LOGGING_ENABLED
            plane.logger.Write_Mode(mode_number(), reason);
#endif
        }
        return true;
    }
    mission_joined = true;
    const bool entered = plane.set_mode(*this, reason);
    mission_joined = false;
    return entered;
}

// returns true if the vehicle can be armed in this mode
bool ModeAutoRTL::_pre_arm_checks(size_t buflen, char *buffer) const
{
    return false;
}
