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
    if (!quadplane.available()) {
        return;
    }

    AP_ReturnEnergyMonitor::VehicleState state {};
    state.armed = arming.is_armed();
    state.likely_flying = get_likely_flying();
    if (quadplane.in_vtol_mode()) {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::HOVER;
    } else if (quadplane.in_assisted_flight()) {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::TRANSITION;
    } else {
        state.flight_type = AP_ReturnEnergyMonitor::FlightType::FIXED_WING;
    }
    state.landing_descent = quadplane.in_vtol_land_descent() || control_mode == &mode_qland;
    state.return_destination = calc_best_rally_or_home_location(current_loc, home.alt + quadplane.qrtl_alt_m*100UL);
    const float dist_m = current_loc.get_distance(state.return_destination);
    state.landing_alt_m = quadplane.qrtl_alt_m;
    // QRTL descends to home's altitude from the destination's, which
    // for a rally point may be above Q_RTL_ALT
    int32_t dest_alt_cm;
    if (state.return_destination.get_alt_cm(Location::AltFrame::ABOVE_HOME, dest_alt_cm)) {
        state.landing_alt_m = MAX(state.landing_alt_m, dest_alt_cm * 0.01);
    }
    const bool no_approach = quadplane.approach_disabled(dist_m) || dist_m < quadplane.transition_threshold_m();
    // QRTL from fixed-wing flight with no approach transitions and flies
    // the whole return in hover.  From hover flight QRTL may make a
    // fixed-wing approach, but hover is assumed as the more expensive
    state.hover_return = state.flight_type == AP_ReturnEnergyMonitor::FlightType::HOVER || no_approach;
    if (no_approach) {
        // QRTL makes no fixed wing approach, so the hover landing
        // starts from the current height
        float pos_d_m;
        ahrs.get_relative_position_D_home(pos_d_m);
        state.landing_alt_m = MAX(state.landing_alt_m, -pos_d_m);
    }
    state.landing_time_s = quadplane.landing_descent_time_s(state.landing_alt_m) + QRTL_LANDING_POSITIONING_S;
    if (state.flight_type == AP_ReturnEnergyMonitor::FlightType::HOVER) {
        // QRTL from hover flight first climbs in place
        state.hover_return_climb_m = MAX(mode_qrtl.get_VTOL_return_climb_m(dist_m), 0);
    }
    state.hover_climb_speed_ms = quadplane.wp_nav->get_default_speed_up_ms();
    state.hover_return_speed_ms = quadplane.wp_nav->get_default_speed_NE_ms();
    state.airspeed_control = TECS_controller.use_airspeed();
    state.cruise_airspeed_ms = aparm.airspeed_cruise;
    state.throttle_pct = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    state.cruise_throttle_pct = aparm.throttle_cruise;
    if (control_mode->use_battery_compensation()) {
        // the throttle output is already scaled by battery compensation
        state.cruise_throttle_pct = g2.fwd_batt_cmp.apply_throttle(state.cruise_throttle_pct);
    }
    state.min_groundspeed_ms = aparm.min_groundspeed;
    state.max_airspeed_ms = aparm.airspeed_max;

    g2.return_energy_monitor.update(state);
#endif // HAL_QUADPLANE_ENABLED
}

#endif // AP_RETURN_ENERGY_MONITOR_ENABLED
