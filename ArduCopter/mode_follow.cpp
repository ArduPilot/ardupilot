#include "Copter.h"

#if MODE_FOLLOW_ENABLED

/*
 * mode_follow.cpp - follow another mavlink-enabled vehicle by system id
 *
 * TODO: stick control to move around on sphere
 * TODO: stick control to change sphere diameter
 * TODO: "channel 7 option" to lock onto "pointed at" target
 * TODO: do better in terms of loitering around the moving point; may need a PID?  Maybe use loiter controller somehow?
 * TODO: extrapolate target vehicle position using its velocity and acceleration
 * Fence and proximity velocity limiting uses AC_Avoid (AP_AVOIDANCE_ENABLED).
 */

// Return true if this mode is enabled, used by MAVLink available modes
bool ModeFollow::enabled() const
{
    return g2.follow.enabled();
}

// initialise follow mode
bool ModeFollow::init(const bool ignore_checks)
{
    if (!enabled()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Set FOLL_ENABLE = 1");
        return false;
    }

#if HAL_MOUNT_ENABLED
    AP_Mount *mount = AP_Mount::get_singleton();
    // follow the lead vehicle using sysid
    if (g2.follow.option_is_enabled(AP_Follow::Option::MOUNT_FOLLOW_ON_ENTER) && mount != nullptr) {
        mount->set_target_sysid(g2.follow.get_target_sysid());
    }
#endif

    // initialise horizontal speed, acceleration
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // initialize vertical speeds and acceleration
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // initialise velocity controller
    pos_control->D_init_controller();
    pos_control->NE_init_controller();

    // initialise yaw
    auto_yaw.set_mode_to_default(false);

    return true;
}

// perform cleanup required when leaving follow mode
void ModeFollow::exit()
{
    g2.follow.clear_offsets_if_required();
}

void ModeFollow::run()
{
    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // Initialize follow offset if not yet set.
    // Prevents vehicle from starting directly on top of the lead vehicle.
    g2.follow.init_offsets_if_required();

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    float yaw_rad = attitude_control->get_att_target_euler_rad().z;
    float yaw_rate_rads = 0.0f;

    Vector3p pos_ofs_ned_m;  // vector to lead vehicle + offset
    Vector3f vel_ofs_ned_ms;  // velocity of lead vehicle + offset
    Vector3f accel_ofs_ned_mss;  // accel of lead vehicle + offset
    if (g2.follow.get_ofs_pos_vel_accel_NED_m(pos_ofs_ned_m, vel_ofs_ned_ms, accel_ofs_ned_mss)) {

        float target_heading_deg = 0.0f;
        float target_heading_rate_degs = 0.0f;
        g2.follow.get_target_heading_deg(target_heading_deg);
        g2.follow.get_target_heading_rate_degs(target_heading_rate_degs);

        pos_control->input_pos_vel_accel_NE_m(pos_ofs_ned_m.xy(), vel_ofs_ned_ms.xy(), accel_ofs_ned_mss.xy(), false);

        float pos_ofs_d_m = pos_ofs_ned_m.z;
        pos_control->input_pos_vel_accel_D_m(pos_ofs_d_m, vel_ofs_ned_ms.z, accel_ofs_ned_mss.z, false);

        // Determine desired yaw behavior based on configured follow mode
        switch (g2.follow.get_yaw_behave()) {
            case AP_Follow::YAW_BEHAVE_FACE_LEAD_VEHICLE: {
                // Face the target directly
                Vector3p pos_ned_m;  // vector to lead vehicle
                Vector3f vel_ned_ms;  // velocity of lead vehicle
                Vector3f accel_ned_mss;  // accel of lead vehicle
                if (g2.follow.get_target_pos_vel_accel_NED_m(pos_ned_m, vel_ned_ms, accel_ned_mss)) {
                    const Vector2p vec_to_lead_ne_m = pos_ned_m.xy() - pos_control->get_pos_target_NED_m().xy();
                    if (vec_to_lead_ne_m.length_squared() > 1.0) {
                        yaw_rad = vec_to_lead_ne_m.angle();
                    }
                }
                break;
            }

            case AP_Follow::YAW_BEHAVE_SAME_AS_LEAD_VEHICLE: {
                // Match the heading of the lead vehicle
                yaw_rad = radians(target_heading_deg);
                yaw_rate_rads = radians(target_heading_rate_degs);
                break;
            }

            case AP_Follow::YAW_BEHAVE_DIR_OF_FLIGHT: {
                // Face the direction of travel
                if (vel_ofs_ned_ms.xy().length_squared() > 1.0) {
                    yaw_rad = vel_ofs_ned_ms.xy().angle();
                }
                break;
            }

            case AP_Follow::YAW_BEHAVE_NONE:
            default:
                // do nothing
               break;

        }
    } else {
        // Target data is invalid; hold position using zero velocity and acceleration inputs
        Vector2f vel_ne_zero;
        Vector2f accel_ne_zero;
        pos_control->input_vel_accel_NE_m(vel_ne_zero, accel_ne_zero, false);
        float vel_d_zero = 0.0;
        pos_control->input_vel_accel_D_m(vel_d_zero, 0.0, false);
        yaw_rate_rads = 0.0f;
    }

    // Limit the combined shaped velocity and position correction, including
    // proximity backup when target data is invalid.
#if AP_AVOIDANCE_ENABLED
    pos_control->update_NED_controller(FUNCTOR_BIND_MEMBER(&ModeFollow::avoid_velocity, void, Vector3f &));
#else
    pos_control->NE_update_controller();
    pos_control->D_update_controller();
#endif

    // call attitude controller
    attitude_control->input_thrust_vector_heading_rad(pos_control->get_thrust_vector(), yaw_rad, yaw_rate_rads);
}

#if AP_AVOIDANCE_ENABLED
void ModeFollow::avoid_velocity(Vector3f &vel_ned_ms)
{
    // Compare in AC_Avoid's native units so an inactive constraint does not
    // rebase the reference just because of an NED/NEU conversion round trip.
    const Vector3f original_neu_cms{vel_ned_ms.x * 100.0f, vel_ned_ms.y * 100.0f, -vel_ned_ms.z * 100.0f};
    Vector3f vel_neu_cms = original_neu_cms;
    copter.avoid.adjust_velocity(vel_neu_cms,
                                pos_control->NE_get_pos_p().kP(), pos_control->NE_get_max_accel_mss() * 100.0f,
                                pos_control->D_get_pos_p().kP(), pos_control->D_get_max_accel_mss() * 100.0f, G_Dt);
    if (vel_neu_cms.xy() != original_neu_cms.xy()) {
        vel_ned_ms.xy() = vel_neu_cms.xy() * 0.01f;
    }
    if (!is_equal(vel_neu_cms.z, original_neu_cms.z)) {
        vel_ned_ms.z = -vel_neu_cms.z * 0.01f;
    }
}
#endif

bool ModeFollow::set_speed_NE_ms(float speed_ne_ms)
{
    pos_control->NE_set_max_speed_accel_m(speed_ne_ms, wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(speed_ne_ms, wp_nav->get_wp_acceleration_mss());
    return true;
}

bool ModeFollow::set_speed_up_ms(float speed_up_ms)
{
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), speed_up_ms, wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), speed_up_ms, wp_nav->get_accel_D_mss());
    return true;
}

bool ModeFollow::set_speed_down_ms(float speed_down_ms)
{
    pos_control->D_set_max_speed_accel_m(speed_down_ms, wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(speed_down_ms, wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    return true;
}

float ModeFollow::wp_distance_m() const
{
    return g2.follow.get_distance_to_target_m();
}

float ModeFollow::wp_bearing_deg() const
{
    return g2.follow.get_bearing_to_target_deg();
}

// Returns the setpoint being tracked, with the follow offset applied
bool ModeFollow::get_nav_target(NavTarget &target) const
{
    // position, velocity and acceleration of the lead vehicle with the follow
    // offset applied, read together under AP_Follow's semaphore because this
    // is also called from the scripting and DDS threads. This is the estimate
    // run() feeds to the position controller; the position is returned in the
    // FOLL_ALT_TYPE frame that scripting has always received.
    if (!g2.follow.get_target_location_vel_accel_ofs(target.loc, target.vel_ned_ms, target.accel_ned_mss)) {
        return false;
    }

    target.type_mask &= ~(POSITION_TARGET_TYPEMASK_X_IGNORE |
                          POSITION_TARGET_TYPEMASK_Y_IGNORE |
                          POSITION_TARGET_TYPEMASK_Z_IGNORE |
                          POSITION_TARGET_TYPEMASK_VX_IGNORE |
                          POSITION_TARGET_TYPEMASK_VY_IGNORE |
                          POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                          POSITION_TARGET_TYPEMASK_AX_IGNORE |
                          POSITION_TARGET_TYPEMASK_AY_IGNORE |
                          POSITION_TARGET_TYPEMASK_AZ_IGNORE);

    return true;
}

#endif // MODE_FOLLOW_ENABLED
