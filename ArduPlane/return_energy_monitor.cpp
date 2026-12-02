#include "Plane.h"

#if AP_RETURN_ENERGY_MONITOR_ENABLED

// time a QRTL landing spends positioning over the destination and
// detecting touchdown, in addition to its descent.  About 27s in SITL
static constexpr float QRTL_LANDING_POSITIONING_S = 30;

/*
  supply the return energy monitor with the vehicle's flight state.
  Only quadplanes are supported for now
 */
void Plane::update_return_energy_monitor(void)
{
#if HAL_QUADPLANE_ENABLED
    const bool supported = quadplane.available();
#else
    const bool supported = false;
#endif
    if (!supported) {
        // enabled on a plane that is not a quadplane, say so once a
        // flight rather than staying silent
        // the arming time catches a disarm and rearm between two updates
        const uint64_t arm_time_us = arming.arm_time_us();
        if (arm_time_us != 0 && arm_time_us != rem_unsupported_arm_time_us &&
            g2.return_energy_monitor.enabled()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "REM requires a QuadPlane");
            rem_unsupported_arm_time_us = arm_time_us;
        }
        return;
    }

#if HAL_QUADPLANE_ENABLED

    AP_ReturnEnergyMonitor::VehicleState state {};
    state.armed = arming.is_armed();
    if (!g2.return_energy_monitor.enabled()) {
        // the monitor only needs to see that it is disabled, and
        // whether energy counting fails in flight
        g2.return_energy_monitor.update(state);
        return;
    }
    state.arm_time_us = arming.arm_time_us();
    state.likely_flying = get_likely_flying();
    if (quadplane.in_vtol_mode()) {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::HOVER;
    } else if (quadplane.in_assisted_flight()) {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::TRANSITION;
    } else {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::FIXED_WING;
    }
    state.landing_descent = quadplane.in_vtol_land_descent() || control_mode == &mode_qland;
    if (control_mode == &mode_qrtl && mode_qrtl.returning()) {
        // QRTL keeps the destination it chose, even if a rally point
        // becomes closer
        state.return_destination = next_WP_loc;
    } else if (control_mode == &mode_rtl) {
        // RTL also keeps the destination do_RTL() chose on entry, at
        // RTL_ALTITUDE for home.  QRTL takes over at that height and
        // lands from it, except that a VTOL approach first loiters down
        // to Q_RTL_ALT in fixed-wing flight
        state.return_destination = next_WP_loc;
        if (quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL &&
            next_WP_loc.lat == home.lat && next_WP_loc.lng == home.lng) {
            state.return_destination.set_alt_cm(home.alt + quadplane.qrtl_alt_m*100UL, Location::AltFrame::ABSOLUTE);
        }
    } else {
        state.return_destination = calc_best_rally_or_home_location(current_loc, home.alt + quadplane.qrtl_alt_m*100UL);
    }
    const float dist_m = current_loc.get_distance(state.return_destination);
    state.landing_alt_m = quadplane.qrtl_alt_m;
    // QRTL descends to home's altitude from the destination's, which
    // for a rally point may be above Q_RTL_ALT
    int32_t dest_alt_cm;
    if (state.return_destination.get_alt_cm(Location::AltFrame::ABOVE_HOME, dest_alt_cm)) {
        state.landing_alt_m = MAX(state.landing_alt_m, dest_alt_cm * 0.01);
    }
    // QRTL starts to airbrake at its stopping distance plus 2s, which
    // close in may be beyond the transition threshold
    const float airbrake_dist_m = quadplane.stopping_distance_m() + 2 * ahrs.groundspeed();
    bool no_approach;
    if (control_mode == &mode_rtl && quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL &&
        state.flight_type == AP_ReturnEnergyMonitor::FlightType::FIXED_WING) {
        // a VTOL approach loiters down and approaches in fixed-wing
        // flight however close it starts
        no_approach = false;
    } else if (control_mode == &mode_qrtl && quadplane.poscontrol.get_state() == QuadPlane::QPOS_APPROACH) {
        // a fixed-wing approach under way only checks the airbrake distance
        no_approach = dist_m < airbrake_dist_m;
    } else {
        no_approach = quadplane.approach_disabled(dist_m) ||
            dist_m < MAX(quadplane.transition_threshold_m(), airbrake_dist_m);
    }
    // QRTL from fixed-wing flight with no approach transitions and flies
    // the whole return in hover.  From hover flight QRTL may make a
    // fixed-wing approach, but hover is assumed as the more expensive
    state.hover_return = state.flight_type == AP_ReturnEnergyMonitor::FlightType::HOVER || no_approach;
    if (!state.hover_return && is_positive(quadplane.approach_distance_m)) {
        // QRTL flies the last Q_APPROACH_DIST in hover
        state.hover_approach_m = quadplane.approach_distance_m;
    }
    if (state.flight_type == AP_ReturnEnergyMonitor::FlightType::HOVER) {
        // QRTL from hover flight first climbs in place
        state.hover_return_climb_m = MAX(mode_qrtl.get_VTOL_return_climb_m(dist_m), 0);
    }
    float pos_d_m;
    ahrs.get_relative_position_D_home(pos_d_m);
    if (no_approach ||
        (state.flight_type == AP_ReturnEnergyMonitor::FlightType::HOVER &&
         dist_m < mode_qrtl.get_VTOL_return_radius())) {
        // QRTL makes no fixed wing approach, or from hover flight inside
        // its return radius goes straight to POSITION1, so the hover
        // landing starts from the height reached after any climb
        state.landing_alt_m = MAX(state.landing_alt_m, -pos_d_m + state.hover_return_climb_m);
    }
    state.landing_time_s = quadplane.landing_descent_time_s(state.landing_alt_m) + QRTL_LANDING_POSITIONING_S +
        MAX(quadplane.qrtl_pause_time.get(), 0);
    state.hover_climb_speed_ms = quadplane.wp_nav->get_default_speed_up_ms();
    state.hover_return_speed_ms = quadplane.wp_nav->get_default_speed_NE_ms();
    // the synthetic airspeed TECS uses in a transition stays latched in
    // modes that do not run TECS, so is not the airspeed control of the return
    state.airspeed_control = TECS_controller.use_airspeed_outside_transition();
    state.cruise_airspeed_ms = aparm.airspeed_cruise;
    state.throttle_pct = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    state.cruise_throttle_setting_pct = aparm.throttle_cruise;
    // the return is flown with battery compensation, so learn cruise
    // at the compensated trim, also in manual throttle modes
    state.cruise_throttle_pct = g2.fwd_batt_cmp.apply_throttle(state.cruise_throttle_setting_pct);
    state.min_groundspeed_ms = aparm.min_groundspeed;
    state.max_airspeed_ms = aparm.airspeed_max;

    g2.return_energy_monitor.update(state);
#endif // HAL_QUADPLANE_ENABLED
}

#endif // AP_RETURN_ENERGY_MONITOR_ENABLED
