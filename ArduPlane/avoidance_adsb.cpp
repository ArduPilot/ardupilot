
#include <stdio.h>
#include "Plane.h"

#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
void Plane::avoidance_adsb_update(void)
{
#if HAL_ADSB_ENABLED
    adsb.update();
#endif  // HAL_ADSB_ENABLED
#if AP_ADSB_AVOIDANCE_ENABLED
    avoidance_adsb.update();
#endif  // AP_ADSB_AVOIDANCE_ENABLED
}
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED

#if AP_ADSB_AVOIDANCE_ENABLED
MAV_COLLISION_ACTION AP_Avoidance_Plane::handle_avoidance(const AP_Avoidance::Obstacle *obstacle, MAV_COLLISION_ACTION requested_action)
{
    MAV_COLLISION_ACTION actual_action = requested_action;
    bool failsafe_state_change = false;

    // check for changes in failsafe
    if (!plane.failsafe.adsb) {
        plane.failsafe.adsb = true;
        failsafe_state_change = true;
        // record flight mode in case it's required for the recovery
        prev_control_mode_number = plane.control_mode->mode_number();
    }

    // take no action in some flight modes
    bool flightmode_prohibits_action = false;
    if (plane.control_mode == &plane.mode_manual ||
        (plane.control_mode == &plane.mode_auto && !plane.auto_state.takeoff_complete) ||
        (plane.flight_stage == AP_FixedWing::FlightStage::LAND) || // TODO: consider allowing action during approach
        plane.control_mode == &plane.mode_autotune) {
        flightmode_prohibits_action = true;
    }
#if HAL_QUADPLANE_ENABLED
    if (plane.control_mode == &plane.mode_qland) {
        flightmode_prohibits_action = true;
    }
#endif
    if (flightmode_prohibits_action) {
        actual_action = MAV_COLLISION_ACTION_NONE;
    }

    // take action based on requested action
    switch (actual_action) {

        case MAV_COLLISION_ACTION_RTL:
            if (failsafe_state_change) {
                IGNORE_RETURN(plane.set_mode(plane.mode_rtl, ModeReason::AVOIDANCE));
            }
            break;

        case MAV_COLLISION_ACTION_HOVER:
            if (failsafe_state_change) {
#if HAL_QUADPLANE_ENABLED
                if (plane.quadplane.is_flying()) {
                    IGNORE_RETURN(plane.set_mode(plane.mode_qloiter, ModeReason::AVOIDANCE));
                    break;
                }
#endif
                IGNORE_RETURN(plane.set_mode(plane.mode_loiter, ModeReason::AVOIDANCE));
            }
            break;

        case MAV_COLLISION_ACTION_ASCEND_OR_DESCEND: {
            // climb or descend to avoid obstacle
            // keep the previous mode's next_WP_loc here so the plane
            // keeps heading for it (e.g. in AUTO) while changing height;
            // when no vertical action is taken, loc is not used
            Location loc = plane.next_WP_loc;
            if (handle_avoidance_vertical(obstacle, failsafe_state_change, loc)) {
                set_altitude_WP(loc);
            } else {
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
            break;
        }
        case MAV_COLLISION_ACTION_MOVE_HORIZONTALLY: {
            // move horizontally to avoid obstacle
            // enter AVOID_ADSB before copying next_WP_loc: entering it
            // targets the current location, while the previous mode's
            // next_WP_loc can be stale (e.g. FBWA) and its altitude
            // would be kept
            if (!check_flightmode(failsafe_state_change)) {
                actual_action = MAV_COLLISION_ACTION_NONE;
                break;
            }
            Location loc = plane.next_WP_loc;
            if (handle_avoidance_horizontal(obstacle, failsafe_state_change, loc)) {
                set_altitude_WP(loc);
            } else {
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
            break;
        }
        case MAV_COLLISION_ACTION_MOVE_PERPENDICULAR:
        {
            // move horizontally and vertically to avoid obstacle
            // enter AVOID_ADSB before copying next_WP_loc: the previous
            // mode's altitude would be kept whenever no vertical action
            // is taken, see MOVE_HORIZONTALLY above
            if (!check_flightmode(failsafe_state_change)) {
                actual_action = MAV_COLLISION_ACTION_NONE;
                break;
            }
            Location loc = plane.next_WP_loc;
            const bool success_vert = handle_avoidance_vertical(obstacle, failsafe_state_change, loc);
            const bool success_hor = handle_avoidance_horizontal(obstacle, failsafe_state_change, loc);
            if (success_vert || success_hor) {
                set_altitude_WP(loc);
            } else {
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
        }
            break;

        // unsupported actions and those that require no response
        case MAV_COLLISION_ACTION_NONE:
            return actual_action;
        case MAV_COLLISION_ACTION_REPORT:
        default:
            break;
    }

    if (failsafe_state_change) {
        gcs().send_text(MAV_SEVERITY_ALERT, "Avoid: Performing action: %d", actual_action);
    }

    // return with action taken
    return actual_action;
}

void AP_Avoidance_Plane::handle_recovery(RecoveryAction recovery_action)
{
    // check we are coming out of failsafe
    if (plane.failsafe.adsb) {
        plane.failsafe.adsb = false;
        gcs().send_text(MAV_SEVERITY_INFO, "Avoid: Resuming with action: %u", (unsigned)recovery_action);

        // restore flight mode if requested and user has not changed mode since
        if (plane.control_mode_reason == ModeReason::AVOIDANCE) {
            switch (recovery_action) {

            case RecoveryAction::REMAIN_IN_AVOID_ADSB:
                // do nothing, we'll stay in the AVOID_ADSB mode which is guided which will loiter
                break;

            case RecoveryAction::RESUME_PREVIOUS_FLIGHTMODE:
                IGNORE_RETURN(plane.set_mode_by_number(prev_control_mode_number, ModeReason::AVOIDANCE_RECOVERY));
                break;

            case RecoveryAction::RTL:
                IGNORE_RETURN(plane.set_mode(plane.mode_rtl, ModeReason::AVOIDANCE_RECOVERY));
                break;

            case RecoveryAction::RESUME_IF_AUTO_ELSE_LOITER:
                if (prev_control_mode_number == Mode::Number::AUTO) {
                    IGNORE_RETURN(plane.set_mode(plane.mode_auto, ModeReason::AVOIDANCE_RECOVERY));
                } else {
                    // let ModeAvoidADSB continue in its guided
                    // behaviour, but reset the loiter location,
                    // rather than where the avoidance location was
                    plane.set_guided_WP(plane.current_loc);
                }
                break;

            default:
                // user has specified an invalid recovery action;
                // loiter where we are
                plane.set_guided_WP(plane.current_loc);
                break;
            } // switch
        }
    }
}

// check flight mode is avoid_adsb
bool AP_Avoidance_Plane::check_flightmode(bool allow_mode_change)
{
    // ensure plane is in avoid_adsb mode
    if (allow_mode_change && plane.control_mode != &plane.mode_avoidADSB) {
        climbing = false;
#if AP_TERRAIN_AVAILABLE
        // also true without TERRAIN_FOLLOW, e.g. in AUTO with a terrain
        // altitude waypoint
        following_terrain = plane.target_altitude.terrain_following;
#endif
        // entering AVOID_ADSB makes our altitude above sea level the
        // target. Keep our height above terrain if we had one
        if (plane.set_mode(plane.mode_avoidADSB, ModeReason::AVOIDANCE) && following_terrain) {
            set_altitude_target(plane.next_WP_loc);
        }
    }

    // check flight mode
    return (plane.control_mode == &plane.mode_avoidADSB);
}

// get our height above terrain, if we should be following terrain
bool AP_Avoidance_Plane::get_terrain_following_height(float &height_m) const
{
#if AP_TERRAIN_AVAILABLE
    // without terrain data at home the height can't be used for the
    // altitude control
    float unused;
    return (following_terrain || plane.terrain_enabled_in_current_mode()) &&
           !plane.terrain_disabled() &&
           plane.terrain.height_above_terrain(height_m, true) &&
           plane.terrain.height_relative_home_equivalent(height_m, unused, true);
#else
    return false;
#endif
}

// head for loc's altitude straight away
void AP_Avoidance_Plane::set_altitude_target(Location loc)
{
    // an absolute altitude would stop terrain following, so make the same
    // change in height above the terrain below us
    float height_m;
    if (!loc.terrain_alt && get_terrain_following_height(height_m)) {
        loc.set_alt_cm(height_m * 100 + loc.alt - plane.current_loc.alt, Location::AltFrame::ABOVE_TERRAIN);
    }

    // set prev_WP_loc's altitude too, as a terrain target is interpolated
    // between the two
    plane.reset_offset_altitude();
    plane.prev_WP_loc.copy_alt_from(loc);
    plane.next_WP_loc.copy_alt_from(loc);
    plane.set_target_altitude_location(plane.next_WP_loc);
}

// fly to loc, heading for its altitude straight away
void AP_Avoidance_Plane::set_altitude_WP(const Location &loc)
{
    // loc can be very far away, so don't have set_guided_WP() look up the
    // terrain there; it makes the current altitude the target anyway
    Location guided_loc = loc;
    guided_loc.copy_alt_from(plane.current_loc);
    plane.set_guided_WP(guided_loc);

    // We are called at 10Hz, so with the current altitude as the target
    // the plane would never climb or descend
    set_altitude_target(loc);
}

bool AP_Avoidance_Plane::handle_avoidance_vertical(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc)
{
    // ensure copter is in avoid_adsb mode
     if (!check_flightmode(allow_mode_change)) {
         return false;
     }

     // lowest altitude to descend to. As in RTL, RTL_ALTITUDE is a
     // height above terrain when following terrain
     int32_t min_alt_cm = plane.get_RTL_altitude_cm();
     float height_m;
     if (plane.g.RTL_altitude >= 0 && get_terrain_following_height(height_m)) {
         const int32_t min_terrain_alt_cm = plane.current_loc.alt + (plane.g.RTL_altitude - height_m) * 100;
         // without TERRAIN_FOLLOW, RTL wouldn't go below RTL_ALTITUDE
         // above home either
         min_alt_cm = plane.terrain_enabled_in_current_mode() ? min_terrain_alt_cm : MAX(min_alt_cm, min_terrain_alt_cm);
     }
     // no action is taken below AVD_F_ALT_MIN, so don't target below it
     if (_fail_altitude_min_m > 0) {
         min_alt_cm = MAX(min_alt_cm, _fail_altitude_min_m * 100);
     }

     // get best vector away from obstacle
     if (plane.current_loc.alt > obstacle->_location.alt) {
         // should climb, set alt demand to be 10m above us, climb rate will be TECS_CLMB_MAX
         new_loc.set_alt_cm(plane.current_loc.alt + 1000, Location::AltFrame::ABSOLUTE);
         climbing = true;
         return true;

     } else if (plane.current_loc.alt > min_alt_cm) {
         // should descend while above RTL alt
         // TODO: consider using a lower altitude than RTL_altitude since it's default (100m) is quite high
         // Don't target below RTL alt: once the guard above stops the
         // action nothing replaces this target, so the plane would
         // settle up to 10m below RTL alt.
         new_loc.set_alt_cm(MAX(plane.current_loc.alt - 1000, min_alt_cm), Location::AltFrame::ABSOLUTE);
         climbing = false;
         return true;

     } else if (climbing) {
         // the threat is now above us and we can't descend, so stop
         // climbing towards it. Only once, so that we hold this altitude
         // instead of drifting
         new_loc.set_alt_cm(plane.current_loc.alt, Location::AltFrame::ABSOLUTE);
         climbing = false;
         return true;
     }

     return false;
}

bool AP_Avoidance_Plane::handle_avoidance_horizontal(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc)
{
    // ensure plane is in avoid_adsb mode
    if (!check_flightmode(allow_mode_change)) {
        return false;
    }

    // get best vector away from obstacle
    Vector3f velocity_neu;
    if (get_vector_perpendicular(obstacle, velocity_neu)) {
        // remove vertical component
        velocity_neu.z = 0.0f;

        // check for divide by zero
        if (is_zero(velocity_neu.x) && is_zero(velocity_neu.y)) {
            return false;
        }

        // re-normalize
        velocity_neu.normalize();

        // push vector further away.
        velocity_neu *= 10000;

        // set target
        new_loc.offset(velocity_neu.x, velocity_neu.y);
        return true;
    }

    // if we got this far we failed to set the new target
    return false;
}

#endif // AP_ADSB_AVOIDANCE_ENABLED
