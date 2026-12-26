#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQLand::_enter()
{
    vtol_loiter_init();

    quadplane.throttle_wait = false;

    // this also initialises the vertical speed and acceleration limits
    quadplane.setup_target_position();
    poscontrol.set_state(QuadPlane::QPOS_LAND_DESCEND);
    quadplane.last_land_final_agl_m = plane.relative_ground_altitude(RangeFinderUse::TAKEOFF_LANDING);
    quadplane.landing_detect.lower_limit_start_ms = 0;
    quadplane.landing_detect.land_start_ms = 0;
#if AP_LANDINGGEAR_ENABLED
    plane.g2.landing_gear.deploy_for_landing();
#endif

    return true;
}

void ModeQLand::update()
{
    set_vtol_roll_pitch_from_pilot();
}

void ModeQLand::run()
{
    if (quadplane.assist.check_VTOL_recovery()) {
        // use the hover controller to recover from extreme attitudes, this allows
        // for the fixed wing controller to handle the recovery
        vtol_hover_run();
        return;
    }

    // Tailsitters in FW pull up phase of VTOL transition run FW controllers
    if (vtol_tailsitter_transition_run()) {
        return;
    }

    if (quadplane.throttle_wait) {
        vtol_ground_idle();
        vtol_loiter_init();
        vtol_stabilize_fixed_wing();
        return;
    }
    if (!quadplane.motors->armed()) {
        // re-initialise without restarting the landing sequence
        vtol_loiter_init();
        quadplane.init_pilot_vertical_limits();
        quadplane.init_throttle_wait();
    }

    // motors use full range
    quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // horizontal control, this sets nav_roll_cd and nav_pitch_cd for the attitude controller
    vtol_loiter_run_horizontal();
    vtol_run_attitude_pilot_yaw();

    // vertical control
    run_land_descent();
    quadplane.run_z_controller();

    vtol_stabilize_fixed_wing();
}

// set the vertical target for the landing descent and check for landing complete
void ModeQLand::run_land_descent()
{
    // set vertical speed and acceleration limits
    // All limits must be positive
    pos_control->D_set_max_speed_accel_m(quadplane.get_pilot_velocity_z_max_dn_m(), quadplane.pilot_speed_z_max_up_ms, quadplane.pilot_accel_z_mss);

    if (poscontrol.get_state() < QuadPlane::QPOS_LAND_FINAL && quadplane.check_land_final()) {
        poscontrol.set_state(QuadPlane::QPOS_LAND_FINAL);
        quadplane.setup_target_position();
#if AP_ICENGINE_ENABLED
        // cut IC engine if enabled
        if (quadplane.land_icengine_cut != 0) {
            plane.g2.ice_control.engine_control(0, 0, 0, false);
        }
#endif  // AP_ICENGINE_ENABLED
    }
    float height_above_ground = plane.relative_ground_altitude(RangeFinderUse::TAKEOFF_LANDING);
    float descent_rate_ms = quadplane.landing_descent_rate_ms(height_above_ground);

    if (poscontrol.get_state() == QuadPlane::QPOS_LAND_FINAL && !quadplane.option_is_set(QuadPlane::Option::DISABLE_GROUND_EFFECT_COMP)) {
        ahrs.set_touchdown_expected(true);
    }

    pos_control->D_set_pos_target_from_climb_rate_ms(-descent_rate_ms, descent_rate_ms>0);
    quadplane.check_land_complete();
}

#endif
