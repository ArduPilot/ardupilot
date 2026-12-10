#include "mode.h"
#include "Plane.h"

bool ModeGuided::_enter()
{
    plane.guided_throttle_passthru = false;
    /*
      when entering guided mode we set the target as the current
      location. This matches the behaviour of the copter code
    */
    Location loc{plane.current_loc};

#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.guided_mode_enabled()) {
        /*
          if using Q_GUIDED_MODE then project forward by the stopping distance
        */
        loc.offset_bearing(degrees(ahrs.groundspeed_vector().angle()),
                           plane.quadplane.stopping_distance_m());
    }
#endif

    // set guided radius to WP_LOITER_RAD on mode change.
    active_radius_m = 0;

    plane.set_guided_WP(loc);
    return true;
}

// true while update() leaves the vehicle to the QuadPlane
bool ModeGuided::handed_to_quadplane() const
{
#if HAL_QUADPLANE_ENABLED
    return plane.auto_state.vtol_loiter && plane.quadplane.available();
#else
    return false;
#endif
}

void ModeGuided::update()
{
#if HAL_QUADPLANE_ENABLED
    if (handed_to_quadplane()) {
        plane.quadplane.guided_update();
        return;
    }
#endif

    switch (steering()) {
    case Steering::ROLL:
        // Received an external msg that guides roll within g2.guided_timeout
        plane.nav_roll_cd = constrain_int32(plane.guided_state.forced_rpy_cd.x, -plane.roll_limit_cd, plane.roll_limit_cd);
        plane.update_load_factor();
        break;

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    case Steering::HEADING:
    case Steering::COURSE: {
        // guided_state.target_heading is radians at this point between -pi and pi ( defaults to -4 )
        uint32_t tnow = AP_HAL::millis();
        float delta = (tnow - plane.guided_state.target_heading_time_ms) * 1e-3f;
        plane.guided_state.target_heading_time_ms = tnow;

        float error = 0.0f;
        if (plane.guided_state.target_heading_type == GUIDED_HEADING_HEADING) {
            error = wrap_PI(plane.guided_state.target_heading - AP::ahrs().get_yaw_rad());
        } else {
            Vector2f groundspeed = AP::ahrs().groundspeed_vector();
            error = wrap_PI(plane.guided_state.target_heading - atan2f(-groundspeed.y, -groundspeed.x) + M_PI);
        }

        float bank_limit = degrees(atanf(plane.guided_state.target_heading_accel_limit/GRAVITY_MSS)) * 1e2f;
        bank_limit = MIN(bank_limit, plane.roll_limit_cd);

        // push error into AC_PID
        const float desired = plane.g2.guidedHeading.update_error(error, delta, plane.guided_state.target_heading_limit);

        // Check for output saturation
        plane.guided_state.target_heading_limit = fabsf(desired) >= bank_limit;

        plane.nav_roll_cd = constrain_int32(desired, -bank_limit, bank_limit);
        plane.update_load_factor();
        break;
    }
#else
    case Steering::HEADING:
    case Steering::COURSE:
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    case Steering::NAVIGATION:
        plane.calc_nav_roll();
        break;
    }

    if (pitch_forced()) {
        plane.nav_pitch_cd = constrain_int32(plane.guided_state.forced_rpy_cd.y, plane.pitch_limit_min*100, plane.aparm.pitch_limit_max.get()*100);
    } else {
        plane.calc_nav_pitch();
    }

    // Throttle output
    if (plane.guided_throttle_passthru) {
        // manual passthrough of throttle in fence breach
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.get_throttle_input(true));

    }  else if (throttle_forced()) {
        // Received an external msg that guides throttle within g2.guided_timeout?
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.guided_state.forced_throttle);

    } else {
        // TECS control
        plane.calc_throttle();

    }

}

// what update() steers by
ModeGuided::Steering ModeGuided::steering() const
{
    if (handed_to_quadplane()) {
        return Steering::NAVIGATION;
    }
    if (plane.guided_state.last_forced_rpy_ms.x > 0 &&
            millis() - plane.guided_state.last_forced_rpy_ms.x < plane.g2.guided_timeout*1000.0f) {
        return Steering::ROLL;
    }
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // AVOID_ADSB runs update() too, but does not track a heading
    if (plane.control_mode == &plane.mode_guided) {
        switch (plane.guided_state.target_heading_type) {
        case GUIDED_HEADING_HEADING:
            return Steering::HEADING;
        case GUIDED_HEADING_COG:
            return Steering::COURSE;
        case GUIDED_HEADING_NONE:
            break;
        }
    }
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    return Steering::NAVIGATION;
}

// true while update() flies a pitch angle commanded over MAVLink
bool ModeGuided::pitch_forced() const
{
    return !handed_to_quadplane() &&
        plane.guided_state.last_forced_rpy_ms.y > 0 &&
        millis() - plane.guided_state.last_forced_rpy_ms.y < plane.g2.guided_timeout*1000.0f;
}

// true while update() flies a throttle commanded over MAVLink
bool ModeGuided::throttle_forced() const
{
    return !handed_to_quadplane() &&
        plane.aparm.throttle_cruise > 1 &&
        plane.guided_state.last_forced_throttle_ms > 0 &&
        millis() - plane.guided_state.last_forced_throttle_ms < plane.g2.guided_timeout*1000.0f;
}

void ModeGuided::navigate()
{
    plane.update_loiter(active_radius_m);
}

bool ModeGuided::handle_guided_request(Location target_loc)
{
    plane.fix_terrain_WP(target_loc, __AP_LINE__);
    // add home alt if needed
    if (!target_loc.terrain_alt) {
        target_loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }

    plane.set_guided_WP(target_loc);

    return true;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
bool ModeGuided::handle_change_airspeed(const float airspeed, const float acceleration)
{
    // reject airspeeds that are outside of the tuning envelope
    if (airspeed > plane.aparm.airspeed_max || airspeed < plane.aparm.airspeed_min) {
        return false;
    }

    // no need to process any new packet/s with the
    // same airspeed any further, if we are already doing it.
    float new_target_airspeed_cm = airspeed * 100;
    if (is_equal(new_target_airspeed_cm,plane.guided_state.target_airspeed_cm)) { 
        return true;
    }
    plane.guided_state.target_airspeed_cm = new_target_airspeed_cm;
    plane.guided_state.target_airspeed_time_ms = AP_HAL::millis();

    if (is_zero(acceleration)) {
        // the user wanted /maximum acceleration, pick a large value as close enough
        plane.guided_state.target_airspeed_accel = 1000.0f;
    } else {
        plane.guided_state.target_airspeed_accel = fabsf(acceleration);
    }

    // assign an acceleration direction
    if (plane.guided_state.target_airspeed_cm < plane.target_airspeed_cm) {
        plane.guided_state.target_airspeed_accel *= -1.0f;
    }
    return true; 
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

void ModeGuided::set_radius_and_direction(const float radius, const bool direction_is_ccw)
{
    // constrain to (uint16_t) range for update_loiter()
    active_radius_m = constrain_int32(fabsf(radius), 0, UINT16_MAX);
    plane.loiter.direction = direction_is_ccw ? -1 : 1;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
bool Plane::GuidedState::target_location_alt_is_minus_one() const
{
    int32_t target_location_alt = 0;
    UNUSED_RESULT(target_location.get_alt_cm(target_location.get_alt_frame(), target_location_alt));
    return target_location_alt == -1;
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

void ModeGuided::update_target_altitude()
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // target altitude can be negative (e.g. flying below home altitude from the top of a mountain)
    if ((plane.guided_state.target_alt_time_ms != 0) ||
        !plane.guided_state.target_location_alt_is_minus_one()) { // target_alt now defaults to -1, and _time_ms defaults to zero.
        // offboard altitude demanded
        uint32_t now = AP_HAL::millis();
        float delta = 1e-3f * (now - plane.guided_state.target_alt_time_ms);
        plane.guided_state.target_alt_time_ms = now;
        // determine delta accurately as a float
        float delta_amt_f = delta * plane.guided_state.target_alt_rate;
        // then scale x100 to match last_target_alt and convert to a signed int32_t as it may be negative
        int32_t delta_amt_i = (int32_t)(100.0 * delta_amt_f); 
        // To calculate the required velocity (up or down), we need to target and current altitudes in the target frame
        const Location::AltFrame target_frame = plane.guided_state.target_location.get_alt_frame();
        int32_t target_alt_previous_cm;
        if (plane.current_loc.initialised() && plane.guided_state.target_location.initialised() && 
            plane.current_loc.get_alt_cm(target_frame, target_alt_previous_cm)) {
            // create a new interim target location that that takes current_location and moves delta_amt_i in the right direction
            int32_t temp_alt_cm = constrain_int32(plane.guided_state.target_location.alt, target_alt_previous_cm - delta_amt_i,  target_alt_previous_cm + delta_amt_i);
            Location temp_location = plane.guided_state.target_location;
            temp_location.set_alt_cm(temp_alt_cm, target_frame);

            // incrementally step the altitude towards the target            
            plane.set_target_altitude_location(temp_location);
        }
    } else 
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
        {
        Mode::update_target_altitude();
    }
}
