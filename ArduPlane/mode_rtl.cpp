#include "mode.h"
#include "Plane.h"

bool ModeRTL::_enter()
{
    plane.prev_WP_loc = plane.current_loc;
    plane.do_RTL(plane.get_RTL_altitude_cm());
    plane.rtl.done_climb = false;
#if HAL_QUADPLANE_ENABLED
    plane.vtol_approach_s.approach_stage = Plane::VTOLApproach::Stage::RTL;
    reset_fence_recovery();

    // Quadplane specific checks
    if (plane.quadplane.available()) {
        // treat RTL as QLAND if we are in guided wait takeoff state, to cope
        // with failsafes during GUIDED->AUTO takeoff sequence
        if (plane.quadplane.guided_wait_takeoff_on_mode_enter) {
            IGNORE_RETURN(plane.set_mode(plane.mode_qland, ModeReason::QLAND_INSTEAD_OF_RTL));
            return true;
        }

        // if Q_RTL_MODE is QRTL always, immediately switch to QRTL mode
        if (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::QRTL_ALWAYS) {
            IGNORE_RETURN(plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL));
            return true;
        }

        // if VTOL landing is expected and quadplane motors are active and within QRTL radius and under QRTL altitude then switch to QRTL
        const bool vtol_landing = (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL) || (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL);
        if (vtol_landing && (quadplane.motors->get_desired_spool_state() == AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED)) {
            const float distance_m = plane.current_loc.get_distance(plane.next_WP_loc);
            // Preserve the mode 1 radius handoff when already in VTOL flight.
            // Fixed-wing assist and tailsitters can also run the VTOL motors at full spool.
            if (quadplane.rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL &&
                !quadplane.in_assisted_flight() && !quadplane.tailsitter.is_in_fw_flight() &&
                distance_m < qrtl_switch_radius() &&
                defer_qrtl_for_fence()) {
                IGNORE_RETURN(plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL));
                return true;
            }

            float alt_m;
            if ((distance_m < plane.mode_qrtl.get_VTOL_return_radius()) &&
                plane.current_loc.get_alt_m(Location::AltFrame::ABOVE_HOME, alt_m) && (alt_m < plane.quadplane.qrtl_alt_m)) {
                IGNORE_RETURN(plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL));
                return true;
            }
        }
    }
#endif

    return true;
}

void ModeRTL::update()
{
    plane.calc_nav_roll();
    plane.calc_nav_pitch();
    plane.calc_throttle();

    bool alt_threshold_reached = false;
    if (plane.flight_option_enabled(FlightOptions::CLIMB_BEFORE_TURN)) {
        // Climb to RTL_ALTITUDE before turning. This overrides RTL_CLIMB_MIN.
        alt_threshold_reached = plane.current_loc.alt > plane.next_WP_loc.alt;
    } else if (plane.g2.rtl_climb_min > 0) {
        /*
           when RTL first starts limit bank angle to LEVEL_ROLL_LIMIT
           until we have climbed by RTL_CLIMB_MIN meters
           */
        alt_threshold_reached = (plane.current_loc.alt - plane.prev_WP_loc.alt)*0.01 > plane.g2.rtl_climb_min;
    } else {
        return;
    }

    if (!plane.rtl.done_climb && alt_threshold_reached) {
        plane.prev_WP_loc = plane.current_loc;
        plane.setup_alt_slope();
        plane.rtl.done_climb = true;
    }
    if (!plane.rtl.done_climb) {
        // Constrain the roll limit as a failsafe, that way if something goes wrong the plane will
        // eventually turn back and go to RTL instead of going perfectly straight. This also leaves
        // some leeway for fighting wind.
        plane.roll_limit_cd = MIN(plane.roll_limit_cd, plane.g.level_roll_limit*100);
        plane.nav_roll_cd = constrain_int32(plane.nav_roll_cd, -plane.roll_limit_cd, plane.roll_limit_cd);
    }
}

void ModeRTL::navigate()
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available()) {
        const int8_t rtl_mode = plane.quadplane.rtl_mode;
        const bool vtol_approach = rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL;
        const bool recovery_eligible = rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL ||
                                       (vtol_approach && plane.vtol_approach_s.approach_stage == Plane::VTOLApproach::Stage::RTL);
        const bool defer_landing = recovery_eligible && defer_qrtl_for_fence();
        if (!defer_landing || vtol_approach != fence_recovery_vtol_approach) {
            reset_fence_recovery();
        }
        fence_recovery_vtol_approach = vtol_approach;

        if (vtol_approach) {
            if (defer_landing && fence_recovery_in_progress(false)) {
                plane.nav_controller->update_waypoint(plane.current_loc, plane.next_WP_loc);
                return;
            }
            // VTOL approach landing
            AP_Mission::Mission_Command cmd;
            cmd.content.location = plane.next_WP_loc;
            plane.verify_landing_vtol_approach(cmd);
            if (plane.vtol_approach_s.approach_stage == Plane::VTOLApproach::Stage::VTOL_LANDING) {
                IGNORE_RETURN(plane.set_mode(plane.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL));
            }
            return;
        }

        const bool recovering = defer_landing && fence_recovery_in_progress(true);
        if (recovering && plane.g.rtl_autoland == RtlAutoland::RTL_DISABLE) {
            plane.nav_controller->update_waypoint(plane.current_loc, plane.next_WP_loc);
            return;
        }
        if (!recovering && (AP_HAL::millis() - plane.last_mode_change_ms > 1000) && switch_QRTL()) {
            return;
        }
    }
#endif

    uint16_t radius = abs(plane.g.rtl_radius);
    if (radius > 0) {
        plane.loiter.direction = (plane.g.rtl_radius < 0) ? -1 : 1;
    }

    plane.update_loiter(radius);

    if (!plane.auto_state.checked_for_autoland) {
        if ((plane.g.rtl_autoland == RtlAutoland::RTL_IMMEDIATE_DO_LAND_START) ||
            (plane.g.rtl_autoland == RtlAutoland::RTL_THEN_DO_LAND_START &&
            plane.reached_loiter_target() && 
            labs(plane.calc_altitude_error_cm()) < 1000)) {
                // we've reached the RTL point, see if we have a landing sequence
                if (plane.have_position && plane.mission.jump_to_landing_sequence(plane.current_loc)) {
                    // switch from RTL -> AUTO
                    plane.mission.set_force_resume(true);
                    if (plane.set_mode(plane.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                        // return here so we don't change the radius and don't run the rtl update_loiter()
                        return;
                    }
                    // mode change failed, revert force resume flag
                    plane.mission.set_force_resume(false);
                }

                // prevent running the expensive jump_to_landing_sequence
                // on every loop
                plane.auto_state.checked_for_autoland = true;

        } else if (plane.g.rtl_autoland == RtlAutoland::DO_RETURN_PATH_START) {
            if (plane.have_position && plane.mission.jump_to_closest_mission_leg(plane.current_loc)) {
                plane.mission.set_force_resume(true);
                if (plane.set_mode(plane.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                    // return here so we don't change the radius and don't run the rtl update_loiter()
                    return;
                }
                // mode change failed, revert force resume flag
                plane.mission.set_force_resume(false);
            }
            plane.auto_state.checked_for_autoland = true;
        }
    }
}

#if HAL_QUADPLANE_ENABLED
bool ModeRTL::defer_qrtl_for_fence() const
{
#if AP_FENCE_ENABLED
    // An RTL destination outside the fence cannot clear the breach.
    constexpr uint8_t horizontal_fences = AC_FENCE_TYPE_CIRCLE | AC_FENCE_TYPE_POLYGON;
    return plane.fence.get_action() != AC_Fence::Action::REPORT_ONLY &&
           (plane.fence.get_breaches() & plane.fence.get_enabled_fences() & horizontal_fences) &&
           plane.fence.check_location_within_fence(plane.next_WP_loc, horizontal_fences);
#else
    return false;
#endif
}

uint16_t ModeRTL::qrtl_switch_radius() const
{
    const uint16_t radius = abs(plane.g.rtl_radius);
    return radius == 0 ? abs(plane.aparm.loiter_radius) : radius;
}

void ModeRTL::reset_fence_recovery()
{
    fence_recovery_turn_ms = 0;
    fence_recovery_progress_ms = 0;
}

bool ModeRTL::fence_recovery_in_progress(bool wait_for_turn)
{
    constexpr uint32_t turn_grace_ms = 30000;
    constexpr uint32_t progress_timeout_ms = 30000;
    constexpr float progress_step_m = 5.0f;
    const uint32_t now = AP_HAL::millis();
    if (fence_recovery_progress_ms == 0) {
        if (wait_for_turn) {
            if (fence_recovery_turn_ms == 0) {
                fence_recovery_turn_ms = now;
            }
            // Give the outbound turn its own bounded window before measuring
            // inward progress.
            const Vector2f to_destination = plane.current_loc.get_distance_NE(plane.next_WP_loc);
            if (now - fence_recovery_turn_ms < turn_grace_ms &&
                !is_positive(plane.ahrs.groundspeed_vector() * to_destination)) {
                return true;
            }
        }
        fence_recovery_progress_ms = now;
        fence_recovery_best_distance_m = plane.current_loc.get_distance(plane.next_WP_loc);
    }
    // Once progress stalls, allow the regular approach to take over.
    if (now - fence_recovery_progress_ms >= progress_timeout_ms) {
        return false;
    }
    const float distance_m = plane.current_loc.get_distance(plane.next_WP_loc);
    if (distance_m < fence_recovery_best_distance_m - progress_step_m) {
        fence_recovery_progress_ms = now;
        fence_recovery_best_distance_m = distance_m;
    }
    return true;
}

// Switch to QRTL if enabled and within radius
bool ModeRTL::switch_QRTL()
{
    if (plane.quadplane.rtl_mode != QuadPlane::RTL_MODE::SWITCH_QRTL) {
        return false;
    }

    const uint16_t qrtl_radius = qrtl_switch_radius();

    // In RTL, a QuadPlane can switch to QRTL inside the RTL radius, which
    // falls back to the waypoint loiter radius when RTL_RADIUS is zero.
    // The stopping distance also allows a handoff, but it uses total
    // groundspeed, so require progress toward the RTL destination for that check.
    const Vector2f to_destination_ne = plane.current_loc.get_distance_NE(plane.next_WP_loc);
    const bool closing = is_positive(plane.ahrs.groundspeed_vector() * to_destination_ne);
    if (plane.nav_controller->reached_loiter_target() ||
         plane.current_loc.past_interval_finish_line(plane.prev_WP_loc, plane.next_WP_loc) ||
         plane.auto_state.wp_distance < qrtl_radius ||
         (closing && plane.auto_state.wp_distance < plane.quadplane.stopping_distance_m())) {
        IGNORE_RETURN(plane.set_mode(plane.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL));
        return true;
    }

    return false;
}

#endif  // HAL_QUADPLANE_ENABLED
