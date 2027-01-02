#include "Rover.h"

#if MODE_AUTORTL_ENABLED

bool ModeAutoRTL::_enter()
{
    // Check the path before AUTO resets the current navigation target.
    if (!rover.mission.present() || !rover.mission.jump_to_closest_mission_leg(rover.current_loc)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Auto RTL: no return path in mission");
        return false;
    }

    if (!ModeAuto::_enter()) {
        return false;
    }

    // MIS_RESTART must not discard the selected return leg.
    rover.mission.set_force_resume(true);
    return true;
}

void ModeAutoRTL::_exit()
{
    // A mode change can precede the first mission update.
    rover.mission.set_force_resume(false);
    ModeAuto::_exit();
}

#endif
