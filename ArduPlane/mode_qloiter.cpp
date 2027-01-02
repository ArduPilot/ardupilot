#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQLoiter::_enter()
{
    vtol_loiter_init();

    quadplane.init_pilot_vertical_limits();
    quadplane.init_throttle_wait();

    return true;
}

void ModeQLoiter::update()
{
    set_vtol_roll_pitch_from_pilot();
}

// run quadplane loiter controller
void ModeQLoiter::run()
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
        _enter();
    }

    // motors use full range
    quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // horizontal control, this sets nav_roll_cd and nav_pitch_cd for the attitude controller
    vtol_loiter_run_horizontal();
    vtol_run_attitude_pilot_yaw();

    // set vertical speed and acceleration limits
    // All limits must be positive
    pos_control->D_set_max_speed_accel_m(quadplane.get_pilot_velocity_z_max_dn_m(), quadplane.pilot_speed_z_max_up_ms, quadplane.pilot_accel_z_mss);

    // update altitude target and call position controller
    quadplane.set_climb_rate_ms(quadplane.get_pilot_desired_climb_rate_cms() * 0.01);
    quadplane.run_z_controller();

    vtol_stabilize_fixed_wing();
}

#endif
