#include "Copter.h"

#if MODE_AUTO_ENABLED

/*
 * Init and run calls for auto flight mode
 *
 * This file contains the implementation for Land, Waypoint navigation and Takeoff from Auto mode
 * Command execution code should:
 *      a) switch to Auto flight mode with set_mode() function.  This will cause init to be called
 *      b) call one of the submode start functions, e.g. wp_start(), takeoff_start(), land_start()
 *      c) call one of the verify functions, e.g. verify_nav_wp(), verify_takeoff(), verify_land(), repeatedly to check if the command has completed
 * The main loop (i.e. fast loop) will call update_flight_mode() which will in turn call run() which, based upon the _mode submode will call
 *      the correct wp_run, takeoff_run or land_run to actually implement the feature
 */

/*
 *  While in the auto flight mode, navigation or do/now commands can be run.
 *  Code in this file implements the navigation commands
 */

// init - initialise auto controller
bool ModeAuto::init(bool ignore_checks)
{
    auto_RTL = false;
    if (mission.present() || ignore_checks) {
        // reject switching to auto mode if landed with motors armed but first command is not a takeoff (reduce chance of flips)
        if (motors->armed() && copter.ap.land_complete && !mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Auto: Missing Takeoff Cmd");
            return false;
        }

        // set _mode directly rather than via set_submode(): a stale NAV_ATTITUDE_TIME
        // from a previous Auto session must not trigger an EKF failsafe recheck (and
        // possible mode change) from inside init()
        _mode = SubMode::STARTING;

        // stop ROI from carrying over from previous runs of the mission
        // To-Do: reset the yaw as part of wp_start when the previous command was not a wp command to remove the need for this special ROI check
        if (auto_yaw.mode() == AutoYaw::Mode::ROI) {
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }

        // initialise waypoint and spline controller
        wp_nav->wp_and_spline_init_m();

        // initialise desired speed overrides
        desired_speed_override_ms = {0, 0, 0};

        // initialise LOITER_TURNS circle state
        circle = {};

        // set flag to start mission
        waiting_to_start = true;

        // initialise mission change check (ignore results)
        IGNORE_RETURN(mis_change_detector.check_for_mission_change());

        // clear guided limits
        copter.mode_guided.limit_clear();

        // reset flag indicating if pilot has applied roll or pitch inputs during landing
        copter.ap.land_repo_active = false;

#if AC_PRECLAND_ENABLED
        // initialise precland state machine
        copter.precland_statemachine.init();
#endif

        return true;
    } else {
        return false;
    }
}

// stop mission when we leave auto mode
void ModeAuto::exit()
{
    if (copter.mode_auto.mission.state() == AP_Mission::MISSION_RUNNING) {
        copter.mode_auto.mission.stop();
    }
#if HAL_MOUNT_ENABLED
    copter.camera_mount.set_mode_to_default();
#endif  // HAL_MOUNT_ENABLED

    auto_RTL = false;
}

// run - runs the auto controller
//      should be called at 100hz or more
void ModeAuto::run()
{
    // start or update mission
    if (waiting_to_start) {
        // don't start the mission until we have an origin and home, as
        // mission altitudes may be relative to home
        Location loc;
        if (copter.ahrs.get_origin(loc) && copter.ahrs.home_is_set()) {
            // start/resume the mission (based on MIS_RESTART parameter)
            mission.start_or_resume();
            waiting_to_start = false;

            // initialise mission change check (ignore results)
            IGNORE_RETURN(mis_change_detector.check_for_mission_change());
        }
    } else {
        // check for mission changes
        if (mis_change_detector.check_for_mission_change()) {
            // if mission is running restart the current command if it is a waypoint or spline command
            if ((mission.state() == AP_Mission::MISSION_RUNNING) && (_mode == SubMode::WP)) {
                if (mission.restart_current_nav_cmd()) {
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "Auto mission changed, restarted command");
                } else {
                    // failed to restart mission for some reason
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "Auto mission changed but failed to restart command");
                }
            }
        }

        mission.update();
    }

    // call the correct auto controller
    switch (_mode) {

    case SubMode::STARTING:
        // hold position until the mission dispatches the first navigation submode
        loiter_run();
        break;

    case SubMode::TAKEOFF:
        takeoff_run();
        break;

    case SubMode::WP:
    case SubMode::CIRCLE_MOVE_TO_EDGE:
    case SubMode::CIRCLE:
        // the circle orbit is flown as an S-curve waypoint leg
        wp_run();
        break;

    case SubMode::LAND:
        land_run();
        break;

    case SubMode::RTL:
        rtl_run();
        break;

    case SubMode::NAV_GUIDED:
    case SubMode::NAV_SCRIPT_TIME:
#if AC_NAV_GUIDED || AP_EXTERNAL_BINDING_ENABLED
        nav_guided_run();
#endif
        break;

    case SubMode::LOITER:
        loiter_run();
        break;

    case SubMode::LOITER_TO_ALT:
        loiter_to_alt_run();
        break;

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case SubMode::NAV_PAYLOAD_PLACE:
        payload_place.run();
        break;
#endif

    case SubMode::NAV_ATTITUDE_TIME:
        nav_attitude_time_run();
        break;
    }

    // only pretend to be in auto RTL so long as mission still thinks its in a landing sequence or the mission has completed
    const bool auto_rtl_active = mission.get_in_landing_sequence_flag() || mission.get_in_return_path_flag() || mission.state() == AP_Mission::mission_state::MISSION_COMPLETE;
    if (auto_RTL && !auto_rtl_active) {
        auto_RTL = false;
        // log exit from Auto RTL
#if HAL_LOGGING_ENABLED
        copter.logger.Write_Mode((uint8_t)copter.flightmode->mode_number(), ModeReason::AUTO_RTL_EXIT);
#endif
    }
}

// return true if a position estimate is required
bool ModeAuto::requires_position() const
{
    // position estimate is required in all sub modes except attitude control
    return _mode != SubMode::NAV_ATTITUDE_TIME;
}

// set submode.  This may re-trigger the vehicle's EKF failsafe if the new submode requires a position estimate
void ModeAuto::set_submode(SubMode new_submode)
{
    // return immediately if the submode has not been changed
    if (new_submode == _mode) {
        return;
    }

    // backup old mode
    SubMode old_submode = _mode;

    // set mode
    _mode = new_submode;

    // if changing out of the nav-attitude-time submode, recheck the EKF failsafe
    // this may trigger a flight mode change if the EKF failsafe is active
    if (old_submode == SubMode::NAV_ATTITUDE_TIME) {
        copter.failsafe_ekf_recheck();
    }
}

bool ModeAuto::option_is_enabled(Option option) const
{
    return ((copter.g2.auto_options & (uint32_t)option) != 0);
}

bool ModeAuto::allows_arming(AP_Arming::Method method) const
{
    if (auto_RTL) {
        return false;
    }
    return option_is_enabled(Option::AllowArming);
}

#if WEATHERVANE_ENABLED
bool ModeAuto::allows_weathervaning() const
{
    return option_is_enabled(Option::AllowWeatherVaning);
}
#endif

// determine EKF reset handling method based on Auto submode
bool ModeAuto::move_vehicle_on_ekf_reset() const
{
    // decide based on the current submode
    switch (_mode) {
    case SubMode::STARTING:
    case SubMode::TAKEOFF:
    case SubMode::LAND:
    case SubMode::RTL:
    case SubMode::NAV_GUIDED:
    case SubMode::LOITER:
    case SubMode::LOITER_TO_ALT:
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case SubMode::NAV_PAYLOAD_PLACE:
#endif
    case SubMode::NAV_SCRIPT_TIME:
    case SubMode::NAV_ATTITUDE_TIME:
        // these submodes reset their targets so the vehicle does not physically move
        return false;
    case SubMode::WP:
    case SubMode::CIRCLE_MOVE_TO_EDGE:
    case SubMode::CIRCLE:
        // these submodes smoothly move to maintain an absolute position
        // (the circle orbit and the move-to-edge leg are S-curve waypoint legs, like WP)
        return true;
    }

    // should never reach here but just in case
    return true;
}

// Go straight to landing sequence via DO_LAND_START, if succeeds pretend to be Auto RTL mode
bool ModeAuto::jump_to_landing_sequence_auto_RTL(ModeReason reason)
{
    if (!mission.jump_to_landing_sequence(get_stopping_point())) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(Number::AUTO_RTL));
        // make sad noise
        if (copter.ap.initialised) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to AUTO RTL failed: No landing sequence found");
        return false;
    }

    return enter_auto_rtl(reason);
}

// Join mission after DO_RETURN_PATH_START waypoint, if succeeds pretend to be Auto RTL mode
bool ModeAuto::return_path_start_auto_RTL(ModeReason reason)
{
    // reject nested requests to Auto_RTL
    if (auto_RTL_request_active) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mode change to Auto RTL failed: nested request");
        return false;
    }

    auto_RTL_request_active = true;
    const bool success = mission.jump_to_closest_mission_leg(get_stopping_point());
    auto_RTL_request_active = false;
    if (!success) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(Number::AUTO_RTL));
        // make sad noise
        if (copter.ap.initialised) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to AUTO RTL failed: No return path found");
        return false;
    }

    return enter_auto_rtl(reason);
}

// Try join return path else do land start
bool ModeAuto::return_path_or_jump_to_landing_sequence_auto_RTL(ModeReason reason)
{
    // reject nested requests to Auto_RTL
    if (auto_RTL_request_active) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mode change to Auto RTL failed: nested request");
        return false;
    }

    const Location stopping_point = get_stopping_point();
    auto_RTL_request_active = true;
    const bool success = mission.jump_to_closest_mission_leg(stopping_point) || mission.jump_to_landing_sequence(stopping_point);
    auto_RTL_request_active = false;
    if (!success) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(Number::AUTO_RTL));
        // make sad noise
        if (copter.ap.initialised) {
            AP_Notify::events.user_mode_change_failed = 1;
        }
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to AUTO RTL failed: No return path or landing sequence found");
        return false;
    }

    return enter_auto_rtl(reason);
}

// Enter auto rtl pseudo mode
bool ModeAuto::enter_auto_rtl(ModeReason reason) 
{
    mission.set_force_resume(true);

    // if not already in auto switch to auto
    if ((copter.flightmode == this) || set_mode(Mode::Number::AUTO, reason)) {
        auto_RTL = true;
        copter.control_mode_reason = reason;
#if HAL_LOGGING_ENABLED
        // log entry into AUTO RTL
        copter.logger.Write_Mode((uint8_t)copter.flightmode->mode_number(), reason);
#endif

        // make happy noise
        if (copter.ap.initialised) {
            AP_Notify::events.user_mode_change = 1;
        }
        return true;
    }

    // mode change failed, revert force resume flag
    mission.set_force_resume(false);

    LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(Number::AUTO_RTL));
    // make sad noise
    if (copter.ap.initialised) {
        AP_Notify::events.user_mode_change_failed = 1;
    }
    return false;
}

// lua scripts use this to retrieve the contents of the active command
bool ModeAuto::nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4)
{
#if AP_EXTERNAL_BINDING_ENABLED
    if (_mode == SubMode::NAV_SCRIPT_TIME) {
        id = nav_scripting.id;
        cmd = nav_scripting.command;
        arg1 = nav_scripting.arg1;
        arg2 = nav_scripting.arg2;
        arg3 = nav_scripting.arg3;
        arg4 = nav_scripting.arg4;
        return true;
    }
#endif
    return false;
}

// lua scripts use this to indicate when they have complete the command
void ModeAuto::nav_script_time_done(uint16_t id)
{
#if AP_EXTERNAL_BINDING_ENABLED
    if ((_mode == SubMode::NAV_SCRIPT_TIME) && (id == nav_scripting.id)) {
        nav_scripting.done = true;
    }
#endif
}

// loiter_start - initialises loitering in auto mode
//  returns success/failure because this can be called by exit_mission
bool ModeAuto::loiter_start()
{
    // return failure if GPS is bad
    if (!copter.position_ok()) {
        return false;
    }

    // calculate stopping point
    Vector3p stopping_point_ned_m;
    wp_nav->get_wp_stopping_point_NED_m(stopping_point_ned_m);

    // initialise waypoint controller target to stopping point
    wp_nav->set_wp_destination_NED_m(stopping_point_ned_m);

    // hold yaw at current heading
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

    // set submode
    set_submode(SubMode::LOITER);

    return true;
}

// rtl_start - initialises RTL in AUTO flight mode
void ModeAuto::rtl_start()
{
    // call regular rtl flight mode initialisation and ask it to ignore checks
    if (copter.mode_rtl.init(true)) {
        set_submode(SubMode::RTL);
    } else {
        // this should never happen because RTL never fails init if argument is true
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    }
}

// initialise waypoint controller to implement take-off
void ModeAuto::takeoff_start(const Location& dest_loc)
{
    if (!copter.current_loc.initialised()) {
        // this should never happen because mission commands are not executed until
        // the AHRS/EKF origin is set by which time current_loc should also have been set
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return;
    }

    // calculate current and target altitudes
    // by default current_alt_m and alt_target_m are alt-above-EKF-origin
    float alt_target_m;
    bool alt_target_terrain = false;
    float current_alt_m = pos_control->get_pos_estimate_U_m();
    float terrain_u_m;   // terrain's altitude in m above the ekf origin
    if ((dest_loc.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) && wp_nav->get_terrain_U_m(terrain_u_m)) {
        // subtract terrain offset to convert vehicle's alt-above-ekf-origin to alt-above-terrain
        current_alt_m -= terrain_u_m;

        // specify alt_target_m as alt-above-terrain
        alt_target_m = dest_loc.alt * 0.01;
        alt_target_terrain = true;
    } else {
        // set horizontal target
        Location dest(dest_loc);
        dest.lat = copter.current_loc.lat;
        dest.lng = copter.current_loc.lng;

        // get altitude target above EKF origin
        if (!dest.get_alt_m(Location::AltFrame::ABOVE_ORIGIN, alt_target_m)) {
            // this failure could only happen if take-off alt was specified as an alt-above terrain and we have no terrain data
            LOGGER_WRITE_ERROR(LogErrorSubsystem::TERRAIN, LogErrorCode::MISSING_TERRAIN_DATA);
            // fall back to altitude above current altitude
            alt_target_m = current_alt_m + dest.alt * 0.01;
        }
    }

    // sanity check target
    float alt_target_min_m = current_alt_m + (copter.ap.land_complete ? 1.0 : 0.0);
    alt_target_m = MAX(alt_target_m, alt_target_min_m);

    // initialise yaw
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

    // clear i term when we're taking off
    pos_control->D_init_controller();

    // initialise alt for WP_NAVALT_MIN and set completion alt
    auto_takeoff.start_m(alt_target_m, alt_target_terrain);

    // set submode
    set_submode(SubMode::TAKEOFF);
}

// wp_start - initialises waypoint controller to implement flying to a particular destination
bool ModeAuto::wp_start(const Location& dest_loc, float arc_rad)
{
    // init wpnav and set origin if transitioning from takeoff
    if (!wp_nav->is_active()) {
        Vector3p stopping_point_ned_m;
        if (_mode == SubMode::TAKEOFF) {
            Vector3p takeoff_complete_pos_ned_m;
            if (auto_takeoff.get_completion_pos_ned_m(takeoff_complete_pos_ned_m)) {
                stopping_point_ned_m = takeoff_complete_pos_ned_m;
            }
        }
        float des_speed_xy_ms = is_positive(desired_speed_override_ms.xy) ? desired_speed_override_ms.xy : 0;
        wp_nav->wp_and_spline_init_m(des_speed_xy_ms, stopping_point_ned_m);

        // override speeds up and down if necessary
        if (is_positive(desired_speed_override_ms.up)) {
            wp_nav->set_speed_up_ms(desired_speed_override_ms.up);
        }
        if (is_positive(desired_speed_override_ms.down)) {
            wp_nav->set_speed_down_ms(desired_speed_override_ms.down);
        }
    }

    if (!wp_nav->set_wp_destination_loc(dest_loc, arc_rad)) {
        return false;
    }

    // initialise yaw
    // To-Do: reset the yaw only when the previous navigation command is not a WP.  this would allow removing the special check for ROI
    if (auto_yaw.mode() != AutoYaw::Mode::ROI && !(auto_yaw.mode() == AutoYaw::Mode::FIXED && copter.g.wp_yaw_behavior == Copter::WPYawBehavior::NONE)) {
        auto_yaw.set_mode_to_default(false);
    }

    // set submode
    set_submode(SubMode::WP);

    return true;
}

// land_start - initialises controller to implement a landing
void ModeAuto::land_start()
{
    // set horizontal speed and acceleration limits
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // initialise the vertical position controller
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // initialise yaw
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

#if AP_LANDINGGEAR_ENABLED
    // optionally deploy landing gear
    copter.landinggear.deploy_for_landing();
#endif

    // reset flag indicating if pilot has applied roll or pitch inputs during landing
    copter.ap.land_repo_active = false;

    // this will be set true if prec land is later active
    copter.ap.prec_land_active = false;

    // set submode
    set_submode(SubMode::LAND);

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    land_descent_start_alt_m = get_alt_above_ground_m();
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
}

// circle_movetoedge_start - initialise waypoint controller to move to edge of a circle with it's center at the specified location
//  we assume the caller has performed all required GPS_ok checks
void ModeAuto::circle_movetoedge_start(const Location &circle_center, float radius_m)
{
    // set circle center
    copter.circle_nav->set_center(circle_center);

    // set circle radius. The radius is read back so circle.radius_m carries AC_Circle's
    // clamp, and a zero (panorama) radius is stored explicitly because get_radius_m() falls
    // back to the CIRCLE_RADIUS parameter when the commanded radius is zero
    copter.circle_nav->set_radius_m(radius_m);
    circle.radius_m = is_positive(radius_m) ? copter.circle_nav->get_radius_m() : 0.0f;

    // Always fly to the exact edge of the circle first: circle_start() derives the S-curve
    // orbit's radius purely from wp_nav's current destination, with no closed-loop correction
    // across the orbit, so that destination must land exactly on the circle at zero speed.
    // If the vehicle is already there this leg is short and completes within a tick or two,
    // so this costs nothing in the common case.
    Vector3p circle_edge_ned_m;
    float dist_to_edge_m;
    copter.circle_nav->get_closest_point_on_circle_NED_m(circle_edge_ned_m, dist_to_edge_m);

    // initialise wpnav to move to edge of circle.  set_center() has already resolved the
    // command's altitude and frame into the center, and the edge point carries the center's
    // altitude, so the point goes straight through in NED rather than round-tripping via a
    // Location and back
    if (!wp_nav->set_wp_destination_NED_m(circle_edge_ned_m, copter.circle_nav->center_is_terrain_alt())) {
        // failure to set destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
    }

    // if we are outside the circle, point at the edge, otherwise hold yaw
    const float dist_to_center_m = get_horizontal_distance(pos_control->get_pos_estimate_NED_m().xy().tofloat(), copter.circle_nav->get_center_NED_m().xy().tofloat());
    // initialise yaw
    // To-Do: reset the yaw only when the previous navigation command is not a WP.  this would allow removing the special check for ROI
    if (auto_yaw.mode() != AutoYaw::Mode::ROI) {
        if (dist_to_center_m > circle.radius_m && dist_to_center_m > 5.0) {
            auto_yaw.set_mode_to_default(false);
        } else {
            // vehicle is within circle so hold yaw to avoid spinning as we move to edge of circle
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }
    }

    // set the submode to move to the edge of the circle
    set_submode(SubMode::CIRCLE_MOVE_TO_EDGE);
}

// circle_start - begin flying a circular orbit as an S-curve waypoint leg
//   circle_movetoedge_start has already configured circle_nav with the center, radius and
//   altitude frame; those are used here only as a parameter store.  CIRCLE_RATE is read only
//   for the radius-0 panorama spin.
void ModeAuto::circle_start()
{
    // radius-0 panorama: hold the current wp_nav destination (the circle center, already
    // reached by the move-to-edge leg) and spin yaw at the circle rate.  No orbit leg is built,
    // rather than relying on calculate_circle_track()'s degenerate-arc guard to reject a
    // zero-radius orbit, so the hold does not depend on the origin landing exactly on the center.
    if (!is_positive(circle.radius_m)) {
        // a zero radius cannot encode a direction in the mission item (loiter_ccw comes from
        // param3 < 0), so CIRCLE_RATE supplies both the rate and the spin direction
        const float rate_degs = copter.circle_nav->get_rate_degs();
        // use the rate set_fixed_yaw_rad() will actually fly, which is the yaw slew limit for a
        // zero rate and is clamped to that limit above it.  One expression feeds both the yaw
        // command and the duration below so the two cannot disagree
        const float slew_rate_max_rads = attitude_control->get_slew_yaw_max_rads();
        const float rate_rads = is_positive(fabsf(rate_degs)) ? MIN(radians(fabsf(rate_degs)), slew_rate_max_rads)
                                                              : slew_rate_max_rads;
        if (auto_yaw.mode() != AutoYaw::Mode::ROI) {
            // slew the yaw target through the requested turns at the circle rate.  FIXED is an
            // angle target, so unlike a rate command it cannot under-rotate against the yaw slew
            // limit, and it needs no teardown when the command ends
            auto_yaw.set_fixed_yaw_rad(fabsf(circle.turns_signed) * M_2PI, rate_rads,
                                       is_negative(rate_degs) ? -1 : 1, true);
        }

        // the panorama runs for as long as the commanded turns take at that rate, the same way
        // AC_Circle's angle counter measured it
        circle.panorama_start_ms = millis();
        circle.panorama_rate_rads = rate_rads;

        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: circling %.1f turns", (double)fabsf(circle.turns_signed));

        // set submode to circle
        set_submode(SubMode::CIRCLE);
        return;
    }

    // no whole turn has been announced yet
    circle.turns_reported = 0;

    const Vector3p center_ned_m = copter.circle_nav->get_center_NED_m();
    const bool is_terrain_alt = copter.circle_nav->center_is_terrain_alt();

    // start the S-curve orbit leg (origin is the current wp_nav destination, on the circle edge).
    // The orbit is flown at the waypoint speed like any other leg, limited by the corner
    // acceleration through the arc radius
    if (!wp_nav->set_circle_destination_NED_m(center_ned_m.xy().tofloat(), circle.turns_signed, center_ned_m.z, is_terrain_alt)) {
        // failure to set destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: circling %.1f turns", (double)fabsf(circle.turns_signed));

    if (auto_yaw.mode() != AutoYaw::Mode::ROI) {
        auto_yaw.set_mode(AutoYaw::Mode::CIRCLE);
    }

    // set submode to circle
    set_submode(SubMode::CIRCLE);
}

#if AC_NAV_GUIDED
// nav_guided_start - hand over control to external navigation controller in AUTO mode
void ModeAuto::nav_guided_start()
{
    // call regular guided flight mode initialisation
    if (!copter.mode_guided.init(true)) {
        // this should never happen because guided mode never fails to init
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return;
    }

    // initialise guided start time and position as reference for limit checking
    copter.mode_guided.limit_init_time_and_pos();

    // set submode
    set_submode(SubMode::NAV_GUIDED);
}
#endif //AC_NAV_GUIDED

bool ModeAuto::is_landing() const
{
    switch(_mode) {
    case SubMode::LAND:
        return true;
    case SubMode::RTL:
        return copter.mode_rtl.is_landing();
    default:
        return false;
    }
    return false;
}

bool ModeAuto::is_taking_off() const
{
    return ((_mode == SubMode::TAKEOFF) && !auto_takeoff.complete);
}

#if AC_PAYLOAD_PLACE_ENABLED
// PayloadPlace::start_descent - initialise the position controllers for the payload place descent
void PayloadPlace::start_descent()
{
    auto *pos_control = copter.pos_control;
    auto *wp_nav = copter.wp_nav;

    // set horizontal speed and acceleration limits
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // initialise the vertical position controller
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // initialise yaw
    copter.flightmode->auto_yaw.set_mode(Mode::AutoYaw::Mode::HOLD);

    state = PayloadPlace::State::Descent_Start;
}
#endif

// returns true if pilot's yaw input should be used to adjust vehicle's heading
bool ModeAuto::use_pilot_yaw(void) const
{
    // use option bit except during land and RTL
    switch (_mode) {
        case SubMode::LAND:
            return copter.mode_land.use_pilot_yaw();
        case SubMode::RTL:
            return copter.mode_rtl.use_pilot_yaw();
#if AC_NAV_GUIDED
        case SubMode::NAV_GUIDED:
            return copter.mode_guided.use_pilot_yaw();
#endif
        default:
            return !option_is_enabled(Option::IgnorePilotYaw);
    }
}

bool ModeAuto::set_speed_NE_ms(float speed_ne_ms)
{
    copter.wp_nav->set_speed_NE_ms(speed_ne_ms);
    desired_speed_override_ms.xy = speed_ne_ms;
    return true;
}

bool ModeAuto::set_speed_up_ms(float speed_up_ms)
{
    copter.wp_nav->set_speed_up_ms(speed_up_ms);
    desired_speed_override_ms.up = speed_up_ms;
    return true;
}

bool ModeAuto::set_speed_down_ms(float speed_down_ms)
{
    copter.wp_nav->set_speed_down_ms(speed_down_ms);
    desired_speed_override_ms.down = speed_down_ms;
    return true;
}

// start_command - this function will be called when the ap_mission lib wishes to start a new command
bool ModeAuto::start_command(const AP_Mission::Mission_Command& cmd)
{
    switch(cmd.id) {

    ///
    /// navigation commands
    ///
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_TAKEOFF:                   // 22
        do_takeoff(cmd);
        break;

    case MAV_CMD_NAV_WAYPOINT:                  // 16  Navigate to Waypoint
    case MAV_CMD_NAV_ARC_WAYPOINT:              // 36 Navigate to waypoint via an arc
        do_nav_wp(cmd);
        break;

    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_LAND:              // 21 LAND to Waypoint
        do_land(cmd);
        break;

    case MAV_CMD_NAV_LOITER_UNLIM:              // 17 Loiter indefinitely
        do_loiter_unlimited(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TURNS:              //18 Loiter N Times
        do_circle(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TIME:              // 19
        do_loiter_time(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TO_ALT:
        do_loiter_to_alt(cmd);
        break;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:             //20
        do_RTL();
        break;

    case MAV_CMD_NAV_SPLINE_WAYPOINT:           // 82  Navigate to Waypoint using spline
        do_spline_wp(cmd);
        break;

#if AC_NAV_GUIDED
    case MAV_CMD_NAV_GUIDED_ENABLE:             // 92  accept navigation commands from external nav computer
        do_nav_guided_enable(cmd);
        break;
#endif

    case MAV_CMD_NAV_DELAY:                    // 93 Delay the next navigation command
        do_nav_delay(cmd);
        break;

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:              // 94 place at Waypoint
        do_payload_place(cmd);
        break;
#endif

#if AP_EXTERNAL_BINDING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        do_nav_script_time(cmd);
        break;
#endif

    case MAV_CMD_NAV_ATTITUDE_TIME:
        do_nav_attitude_time(cmd);
        break;

    //
    // conditional commands
    //
    case MAV_CMD_CONDITION_DELAY:             // 112
        do_wait_delay(cmd);
        break;

    case MAV_CMD_CONDITION_DISTANCE:             // 114
        do_within_distance(cmd);
        break;

    case MAV_CMD_CONDITION_YAW:             // 115
        do_yaw(cmd);
        break;

    ///
    /// do commands
    ///
    case MAV_CMD_DO_CHANGE_SPEED:             // 178
        do_change_speed(cmd);
        break;

    case MAV_CMD_DO_SET_HOME:             // 179
        do_set_home(cmd);
        break;

    case MAV_CMD_DO_SET_ROI_LOCATION:       // 195
    case MAV_CMD_DO_SET_ROI_NONE:           // 197
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:                // 201
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        // point the copter and camera at a region of interest (ROI)
        // ROI_NONE can be handled by the regular ROI handler because lat, lon, alt are always zero
        do_roi(cmd);
        break;

#if HAL_MOUNT_ENABLED && AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:          // 205
        // point the camera to a specified angle
        do_mount_control(cmd);
        break;
#endif  // HAL_MOUNT_ENABLED && AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED

#if AC_NAV_GUIDED
    case MAV_CMD_DO_GUIDED_LIMITS:                      // 220  accept guided mode limits
        do_guided_limits(cmd);
        break;
#endif

#if AP_WINCH_ENABLED
    case MAV_CMD_DO_WINCH:                             // Mission command to control winch
        do_winch(cmd);
        break;
#endif

    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_DO_LAND_START:
        break;

    default:
        // unable to use the command, allow the vehicle to try the next command
        return false;
    }

    // always return success
    return true;
}

// exit_mission - function that is called once the mission completes
void ModeAuto::exit_mission()
{
    // A recursive AUTO_RTL attempt can complete this mission before AUTO is
    // entered.  Do not let its completion callback affect the active mode.
    if (copter.flightmode != this) {
        return;
    }

    // play a tone
    AP_Notify::events.mission_complete = 1;
    // if we are not on the ground switch to loiter or land
    if (!copter.ap.land_complete) {
        // try to enter loiter but if that fails land
        if (!loiter_start()) {
            set_mode(Mode::Number::LAND, ModeReason::MISSION_END);
        }
    } else {
        // if we've landed it's safe to disarm
        copter.arming.disarm(AP_Arming::Method::MISSIONEXIT);
    }
}

// do_guided - start guided mode
bool ModeAuto::do_guided(const AP_Mission::Mission_Command& cmd)
{
    // only process guided waypoint if we are in guided mode
    if (!copter.flightmode->in_guided_mode()) {
        return false;
    }

    // switch to handle different commands
    switch (cmd.id) {

        case MAV_CMD_NAV_WAYPOINT:
        {
            // set wp_nav's destination
            Location dest(cmd.content.location);
            return copter.mode_guided.set_destination(dest);
        }

        case MAV_CMD_CONDITION_YAW:
            do_yaw(cmd);
            return true;

        default:
            // reject unrecognised command
            return false;
    }

    return true;
}

float ModeAuto::wp_distance_m() const
{
    // the circle orbit is flown as an S-curve waypoint leg, so all submodes use wp_nav
    return wp_nav->get_wp_distance_to_destination_m();
}

float ModeAuto::wp_bearing_deg() const
{
    return degrees(wp_nav->get_wp_bearing_to_destination_rad());
}

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
// the target of the current navigation task of the mission item being flown
bool ModeAuto::get_nav_task_target(Location &target) const
{
    switch (_mode) {
    case SubMode::TAKEOFF:
        return auto_takeoff.get_target(target);
    case SubMode::WP:
    case SubMode::LOITER:
    case SubMode::LOITER_TO_ALT:
    case SubMode::CIRCLE_MOVE_TO_EDGE:
        return get_wp_target(target);
    case SubMode::CIRCLE: {
        Location origin;
        if (!AP::ahrs().get_origin(origin)) {
            return false;
        }
        target = Location::from_ekf_offset_NED_m(copter.circle_nav->get_center_NED_m(), copter.circle_nav->center_is_terrain_alt() ? Location::AltFrame::ABOVE_TERRAIN : Location::AltFrame::ABOVE_ORIGIN);
        return true;
    }
    case SubMode::LAND:
        if (land_state == LandState::FlyToLocation) {
            return get_wp_target(target);
        }
        return get_land_target(target);
    case SubMode::RTL:
        return copter.mode_rtl.get_nav_task_target(target);
    case SubMode::NAV_GUIDED:
        return copter.mode_guided.get_nav_task_target(target);
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case SubMode::NAV_PAYLOAD_PLACE:
        switch (payload_place.state) {
        case PayloadPlace::State::FlyToLocation:
            return get_wp_target(target);
        case PayloadPlace::State::Ascent_Start:
        case PayloadPlace::State::Ascent:
        case PayloadPlace::State::Done:
            return payload_place.get_ascent_target(target);
        default:
            return get_land_target(target);
        }
#endif // AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case SubMode::STARTING:
    case SubMode::NAV_SCRIPT_TIME:
    case SubMode::NAV_ATTITUDE_TIME:
        break;
    }
    return false;
}
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

bool ModeAuto::get_nav_target(NavTarget& target) const
{
    switch (_mode) {
    case SubMode::NAV_GUIDED:
        return copter.mode_guided.get_nav_target(target);
    case SubMode::WP:
    case SubMode::CIRCLE_MOVE_TO_EDGE:
    case SubMode::CIRCLE:
        // the orbit and the move-to-edge leg are wp_nav legs like WP
        return get_wpnav_target(target, true);
    case SubMode::RTL:
        return copter.mode_rtl.get_nav_target(target);
    default:
        return false;
    }
}

/*******************************************************************************
Verify command Handlers

Each type of mission element has a "verify" operation. The verify
operation returns true when the mission element has completed and we
should move onto the next mission element.
Return true if we do not recognize the command so that we move on to the next command
*******************************************************************************/

// verify_command - callback function called from ap-mission at 10hz or higher when a command is being run
//      we double check that the flight mode is AUTO to avoid the possibility of ap-mission triggering actions while we're not in AUTO mode
bool ModeAuto::verify_command(const AP_Mission::Mission_Command& cmd)
{
    if (copter.flightmode != &copter.mode_auto) {
        return false;
    }

    bool cmd_complete = false;

    switch (cmd.id) {
    //
    // navigation commands
    //
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_TAKEOFF:
        cmd_complete = verify_takeoff(cmd);
        break;

    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_ARC_WAYPOINT:
        cmd_complete = verify_nav_wp(cmd);
        break;

    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_LAND:
        cmd_complete = verify_land(cmd);
        break;

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        cmd_complete = payload_place.verify();
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        {
            AP_Mission::ItemProgress progress;
            if (payload_place.state == PayloadPlace::State::FlyToLocation) {
                get_wp_progress(progress);
            } else {
                payload_place.get_progress(progress);
            }
            mission.set_item_progress(cmd.index, progress);
        }
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        break;
#endif

    case MAV_CMD_NAV_LOITER_UNLIM:
        cmd_complete = verify_loiter_unlimited(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TURNS:
        cmd_complete = verify_circle(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TIME:
        cmd_complete = verify_loiter_time(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TO_ALT:
        return verify_loiter_to_alt(cmd);

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        cmd_complete = verify_RTL();
        break;

    case MAV_CMD_NAV_SPLINE_WAYPOINT:
        cmd_complete = verify_spline_wp(cmd);
        break;

#if AC_NAV_GUIDED
    case MAV_CMD_NAV_GUIDED_ENABLE:
        cmd_complete = verify_nav_guided_enable(cmd);
        break;
#endif

     case MAV_CMD_NAV_DELAY:
        cmd_complete = verify_nav_delay(cmd);
        break;

#if AP_EXTERNAL_BINDING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        cmd_complete = verify_nav_script_time(cmd);
        break;
#endif

    case MAV_CMD_NAV_ATTITUDE_TIME:
        cmd_complete = verify_nav_attitude_time(cmd);
        break;

    ///
    /// conditional commands
    ///
    case MAV_CMD_CONDITION_DELAY:
        cmd_complete = verify_wait_delay();
        break;

    case MAV_CMD_CONDITION_DISTANCE:
        cmd_complete = verify_within_distance();
        break;

    case MAV_CMD_CONDITION_YAW:
        cmd_complete = verify_yaw();
        break;

    // do commands (always return true)
    case MAV_CMD_DO_CHANGE_SPEED:
    case MAV_CMD_DO_SET_HOME:
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
#if HAL_MOUNT_ENABLED && AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:
#endif  // HAL_MOUNT_ENABLED && AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
#if AC_NAV_GUIDED
    case MAV_CMD_DO_GUIDED_LIMITS:
#endif
#if AP_FENCE_ENABLED
    case MAV_CMD_DO_FENCE_ENABLE:
#endif
#if AP_WINCH_ENABLED
    case MAV_CMD_DO_WINCH:
#endif
    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_DO_LAND_START:
        cmd_complete = true;
        break;

    default:
        // error message
        gcs().send_text(MAV_SEVERITY_WARNING,"Skipping invalid cmd #%i",cmd.id);
        // return true if we do not recognize the command so that we move on to the next command
        cmd_complete = true;
        break;
    }


    // send message to GCS
    if (cmd_complete) {
        gcs().send_mission_item_reached_message(cmd.index);
    }

    return cmd_complete;
}

// takeoff_run - takeoff in auto mode
//      called by run at 100hz or more
void ModeAuto::takeoff_run()
{
    // if the user doesn't want to raise the throttle we can set it automatically
    // note that this can defeat the disarm check on takeoff
    if (option_is_enabled(Option::AllowTakeOffWithoutRaisingThrottle)) {
        copter.set_auto_armed(true);
    }
    auto_takeoff.run();
}

// wp_run - runs the auto waypoint controller
//      called by run at 100hz or more
void ModeAuto::wp_run()
{
    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run waypoint controller
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    // WP_Nav has set the vertical position control targets
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();

    // call attitude controller with auto yaw
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

// land_run - lands in auto mode
//      called by run at 100hz or more
void ModeAuto::land_run()
{

    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run normal landing or precision landing (if enabled)
    land_run_normal_or_precland();
}

// rtl_run - rtl in AUTO flight mode
//      called by run at 100hz or more
void ModeAuto::rtl_run()
{
    // call regular rtl flight mode run function
    copter.mode_rtl.run(false);

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // record progress once run() may have moved on to the next stage, so
    // that it matches the target, which is read from the current stage
    AP_Mission::ItemProgress progress;
    Location target;
    copter.mode_rtl.get_nav_progress(progress, target);
    mission.set_item_progress(mission.get_current_nav_index(), progress);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
}

#if AC_NAV_GUIDED || AP_EXTERNAL_BINDING_ENABLED
// nav_guided_run - allows control by external navigation controller
//      called by run at 100hz or more
void ModeAuto::nav_guided_run()
{
    // call regular guided flight mode run function
    copter.mode_guided.run();
}
#endif  // AC_NAV_GUIDED || AP_EXTERNAL_BINDING_ENABLED

// loiter_run - loiter in AUTO flight mode
//      called by run at 100hz or more
void ModeAuto::loiter_run()
{
    // loiter runs the same waypoint controller as wp_run
    wp_run();
}

// loiter_to_alt_run - loiter to altitude in AUTO flight mode
//      called by run at 100hz or more
void ModeAuto::loiter_to_alt_run()
{
    // if not auto armed or motor interlock not enabled set throttle to zero and exit immediately
    if (is_disarmed_or_landed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        return;
    }

    // possibly just run the waypoint controller:
    if (!loiter_to_alt.reached_destination_xy) {
        loiter_to_alt.reached_destination_xy = wp_nav->reached_wp_destination_NE();
        if (!loiter_to_alt.reached_destination_xy) {
            wp_run();
            return;
        }
    }

    if (!loiter_to_alt.loiter_start_done) {
        // set horizontal speed and acceleration limits
        pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
        pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

        if (!pos_control->NE_is_active()) {
            pos_control->NE_init_controller();
        }

        loiter_to_alt.loiter_start_done = true;
    }
    const float alt_error_m = copter.current_loc.alt * 0.01 - loiter_to_alt.alt_m;
    if (fabsf(alt_error_m) < 0.05) { // random numbers R US
        loiter_to_alt.reached_alt = true;
    } else if (alt_error_m * loiter_to_alt.alt_error_m < 0) {
        // we were above and are now below, or vice-versa
        loiter_to_alt.reached_alt = true;
    }
    loiter_to_alt.alt_error_m = alt_error_m;

    // loiter...

    land_run_horizontal_control();

    // Compute a vertical velocity demand such that the vehicle
    // approaches the desired altitude.
    float target_climb_rate_ms = sqrt_controller(
        -alt_error_m,
        pos_control->D_get_pos_p().kP(),
        pos_control->D_get_max_accel_mss(),
        G_Dt);
    target_climb_rate_ms = constrain_float(target_climb_rate_ms, -pos_control->get_max_speed_down_ms(), pos_control->get_max_speed_up_ms());

    // get avoidance adjusted climb rate
    target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

#if AP_RANGEFINDER_ENABLED
    // update the vertical offset based on the surface measurement
    copter.surface_tracking.update_surface_offset();
#endif

    // Send the commanded climb rate to the position controller
    pos_control->D_set_pos_target_from_climb_rate_ms(target_climb_rate_ms);

    pos_control->D_update_controller();
}

// maintain an attitude for a specified time
void ModeAuto::nav_attitude_time_run()
{
    // if not auto armed or motor interlock not enabled set throttle to zero and exit immediately
    if (is_disarmed_or_landed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        return;
    }

    // constrain climb rate
    float target_climb_rate_ms = constrain_float(nav_attitude_time.climb_rate_ms, -pos_control->get_max_speed_down_ms(), pos_control->get_max_speed_up_ms());

    // get avoidance adjusted climb rate
    target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

    // limit and scale lean angles
    // todo: change euler magnitiude limit to lean angle limit
    const float angle_limit_rad = MAX(radians(10.0f), MIN(attitude_control->lean_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad()));
    Vector2f target_rp_rad(radians(nav_attitude_time.roll_deg), radians(nav_attitude_time.pitch_deg));
    target_rp_rad.limit_length(angle_limit_rad);

    // send targets to attitude controller
    attitude_control->input_euler_angle_roll_pitch_yaw_rad(target_rp_rad.x, target_rp_rad.y, radians(nav_attitude_time.yaw_deg), true);

    // Send the commanded climb rate to the position controller
    pos_control->D_set_pos_target_from_climb_rate_ms(target_climb_rate_ms);

    pos_control->D_update_controller();
}

#if AC_PAYLOAD_PLACE_ENABLED
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
// progress of the descent and ascent, e.g. distance still to descend
void PayloadPlace::get_progress(AP_Mission::ItemProgress &progress) const
{
    switch (state) {
    case State::Descent:
        // descends until the payload touches down, or at most descent_max_m
        if (is_positive(descent_max_m)) {
            progress.set_distance_traveled(descent_start_altitude_m - copter.pos_control->get_pos_desired_U_m(), descent_max_m);
        }
        break;
    case State::Ascent:
        progress.set_distance_remaining(MAX(get_ascent_alt_m() - copter.pos_control->get_pos_estimate_U_m(), 0.0f));
        break;
    default:
        break;
    }
}

// altitude above the EKF origin the ascent climbs back to.
// descent_start_altitude_m is relative to the position controller's
// terrain offset, which a terrain-relative approach leaves in place
// until the payload is released
float PayloadPlace::get_ascent_alt_m() const
{
    return descent_start_altitude_m - copter.pos_control->get_pos_terrain_D_m();
}

// the ascent climbs back to the altitude the descent started from
bool PayloadPlace::get_ascent_target(Location &target) const
{
    if (!copter.current_loc.initialised()) {
        return false;
    }
    target = Location(copter.current_loc.lat, copter.current_loc.lng, get_ascent_alt_m() * 100, Location::AltFrame::ABOVE_ORIGIN);
    return true;
}
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

// PayloadPlace::run - places an object in auto mode
//      called by run at 100hz or more
void PayloadPlace::run()
{
    const char* prefix_str = "PayloadPlace:";

    if (copter.flightmode->is_disarmed_or_landed()) {
        copter.flightmode->make_safe_ground_handling();
        return;
    }

    // set motors to full range
    copter.motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const uint32_t descent_thrust_cal_duration_ms = 2000; // milliseconds
    const uint32_t placed_check_duration_ms = 500; // how long we have to be below a throttle threshold before considering placed

    auto &g2 = copter.g2;
    auto *attitude_control = copter.attitude_control;
    const auto &pos_control = copter.pos_control;
    const auto &wp_nav = copter.wp_nav;

    // Vertical thrust is taken from the attitude controller before angle boost is added
    const float thrust_level = attitude_control->get_throttle_in();
    const uint32_t now_ms = AP_HAL::millis();

    // relax position target if we might be landed
    // if we discover we've landed then immediately release the load:
    if (copter.ap.land_complete || copter.ap.land_complete_maybe) {
        pos_control->NE_soften_for_landing();
        switch (state) {
        case State::FlyToLocation:
            // this is handled in wp_run()
            break;
        case State::Descent_Start:
            // do nothing on this loop
            break;
        case State::Descent:
            gcs().send_text(MAV_SEVERITY_INFO, "%s landed", prefix_str);
            state = State::Release;
            break;
        case State::Release:
        case State::Releasing:
        case State::Delay:
        case State::Ascent_Start:
        case State::Ascent:
        case State::Done:
            break;
        }
    }

#if AP_GRIPPER_ENABLED
    // if pilot releases load manually:
    if (AP::gripper().valid() && AP::gripper().released()) {
        switch (state) {
        case State::FlyToLocation:
        case State::Descent_Start:
            gcs().send_text(MAV_SEVERITY_INFO, "%s Abort: Gripper Open", prefix_str);
            // Descent_Start has not run so we must also initialise descent_start_altitude_m
            descent_start_altitude_m = pos_control->get_pos_desired_U_m();
            state = State::Done;
            break;
        case State::Descent:
            gcs().send_text(MAV_SEVERITY_INFO, "%s Manual release", prefix_str);
            state = State::Release;
            break;
        case State::Release:
        case State::Releasing:
        case State::Delay:
        case State::Ascent_Start:
        case State::Ascent:
        case State::Done:
            break;
        }
    }
#endif

    switch (state) {
    case State::FlyToLocation:
        if (copter.wp_nav->reached_wp_destination()) {
            start_descent();
        }
        break;

    case State::Descent_Start:
        descent_established_time_ms = now_ms;
        descent_start_altitude_m = pos_control->get_pos_desired_U_m();
        // limiting the decent rate to the limit set in wp_nav is not necessary but done for safety
        descent_speed_ms = MIN((is_positive(g2.pldp_descent_speed_ms)) ? g2.pldp_descent_speed_ms : copter.mode_land.get_land_speed_ms(), wp_nav->get_default_speed_down_ms());
        descent_thrust_level = 1.0;
        state = State::Descent;
        FALLTHROUGH;

    case State::Descent:
        // check maximum decent distance
        if (!is_zero(descent_max_m) &&
            descent_start_altitude_m - pos_control->get_pos_desired_U_m() > descent_max_m) {
            state = State::Ascent_Start;
            gcs().send_text(MAV_SEVERITY_WARNING, "%s Reached maximum descent", prefix_str);
            break;
        }
        // calibrate the decent thrust after aircraft has reached constant decent rate and release if threshold is reached
        if (pos_control->get_vel_desired_U_ms() > -0.95 * descent_speed_ms) {
            // decent rate has not reached descent_speed_ms
            descent_established_time_ms = now_ms;
            break;
        } else if (now_ms - descent_established_time_ms < descent_thrust_cal_duration_ms) {
            // record minimum thrust for descent_thrust_cal_duration_ms
            descent_thrust_level = MIN(descent_thrust_level, thrust_level);
            place_start_time_ms = now_ms;
            break;
        } else if (thrust_level > g2.pldp_thrust_placed_fraction * descent_thrust_level) {
            // thrust is above minimum threshold
            place_start_time_ms = now_ms;
            break;
        } else if (is_positive(g2.pldp_range_finder_maximum_m)) {
            if (!copter.rangefinder_state.enabled) {
                // abort payload place because rangefinder is not enabled
                state = State::Ascent_Start;
                gcs().send_text(MAV_SEVERITY_WARNING, "%s PLDP_RNG_MAX set and rangefinder not enabled", prefix_str);
                break;
            } else if (copter.rangefinder_alt_ok() && (copter.rangefinder_state.glitch_count == 0) && (copter.rangefinder_state.alt_m > g2.pldp_range_finder_maximum_m)) {
                // range finder altitude is above maximum
                place_start_time_ms = now_ms;
                break;
            }
        }

        // If we get here:
        // 1. we have reached decent velocity
        // 2. measured the thrust level required for decent
        // 3. detected that our thrust requirements have reduced
        // 4. rangefinder range has dropped below minimum if set
        // 5. place_start_time_ms has been initialised

        // payload touchdown must be detected for 0.5 seconds

        if (now_ms - place_start_time_ms > placed_check_duration_ms) {
            state = State::Release;
            gcs().send_text(MAV_SEVERITY_INFO, "%s payload release thrust threshold: %f", prefix_str, static_cast<double>(g2.pldp_thrust_placed_fraction * descent_thrust_level));
        }
        break;

    case State::Release:
        release_time_ms = now_ms;
        // Reinitialise vertical position controller to remove discontinuity due to touch down of payload
        pos_control->D_init_controller_no_descent();
#if AP_GRIPPER_ENABLED
        if (AP::gripper().valid()) {
            gcs().send_text(MAV_SEVERITY_INFO, "%s Releasing the gripper", prefix_str);
            AP::gripper().release();
            state = State::Releasing;
        } else {
            state = State::Delay;
        }
#else
        state = State::Delay;
#endif
        break;

    case State::Releasing:
#if AP_GRIPPER_ENABLED
        if (AP::gripper().valid() && !AP::gripper().released()) {
            break;
        }
#endif
        state = State::Delay;
        FALLTHROUGH;

    case State::Delay:
        // If we get here we have finished releasing the gripper
        if (now_ms - release_time_ms < g2.pldp_delay_s * 1000.0) {
            break;
        }
        FALLTHROUGH;

    case State::Ascent_Start:
        state = State::Ascent;
        FALLTHROUGH;

    case State::Ascent: {
        // Ascent complete when we are less than 10% of the stopping
        // distance from the target altitude stopping distance from
        // vel_threshold_fraction * max velocity
        const float vel_threshold_fraction = 0.1;
        const float stop_distance_m = 0.5 * sq(vel_threshold_fraction * copter.pos_control->get_max_speed_up_ms()) / copter.pos_control->D_get_max_accel_mss();
        bool reached_altitude = pos_control->get_pos_desired_U_m() >= descent_start_altitude_m - stop_distance_m;
        if (reached_altitude) {
            state = State::Done;
        }
        break;
    }
    case State::Done:
        break;
    default:
        // this should never happen
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        break;
    }

    switch (state) {
    case State::FlyToLocation:
        // this should never happen
        return copter.mode_auto.wp_run();
    case State::Descent_Start:
    case State::Descent:
        copter.flightmode->land_run_horizontal_control();
        // update altitude target and call position controller
        pos_control->D_set_pos_target_from_climb_rate_ms(-descent_speed_ms, true);
        break;
    case State::Release:
    case State::Releasing:
    case State::Delay:
    case State::Ascent_Start:
        copter.flightmode->land_run_horizontal_control();
        // update altitude target and call position controller
        pos_control->D_set_pos_target_from_climb_rate_ms(0.0);
        break;
    case State::Ascent:
    case State::Done:
        float vel_d_zero = 0.0;
        copter.flightmode->land_run_horizontal_control();
        float pos_d_m = -descent_start_altitude_m;
        pos_control->input_pos_vel_accel_D_m(pos_d_m, vel_d_zero, 0.0);
        break;
    }
    pos_control->D_update_controller();
}
#endif

// subtract position controller offsets from target location
// should be used when the location will be used as a target for the position controller
void ModeAuto::subtract_pos_offsets(Location& target_loc) const
{
    // subtract position controller offsets from target location
    const Vector3p& pos_ofs_ned_m = pos_control->get_pos_offset_NED_m();
    target_loc.offset(-pos_ofs_ned_m);
}

/********************************************************************************/
// Nav (Must) commands
/********************************************************************************/

// do_takeoff - initiate takeoff navigation command
void ModeAuto::do_takeoff(const AP_Mission::Mission_Command& cmd)
{
    // Set wp navigation target to safe altitude above current position
    takeoff_start(cmd.content.location);
}

// get the Location portion of a command.  If the command's lat and lon and/or alt are zero the default_loc's lat,lon and/or alt are returned instead
// returns false if the location cannot be determined which only happens if the terrain data is unavailable
bool ModeAuto::get_loc_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc, Location& loc) const
{
    if (!AP_Mission::cmd_has_location(cmd.id)) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return false;
    }

    loc = cmd.content.location;

    // use current lat, lon if zero
    if (loc.lat == 0 && loc.lng == 0) {
        loc.lat = default_loc.lat;
        loc.lng = default_loc.lng;
    }

    // use default altitude if not provided in cmd
    if (loc.alt == 0) {
        // set to default_loc's altitude but in command's alt frame
        // note that this may use the terrain database
        float default_alt_m;
        if (!default_loc.get_alt_m(loc.get_alt_frame(), default_alt_m)) {
            return false;
        }
        loc.set_alt_m(default_alt_m, loc.get_alt_frame());
    }

    return true;
}

// do_nav_wp - initiate move to next waypoint
void ModeAuto::do_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    // calculate default location used when lat, lon or alt is zero
    Location default_loc = copter.current_loc;

    // subtract position offsets
    subtract_pos_offsets(default_loc);

    if (wp_nav->is_active() && wp_nav->reached_wp_destination()) {
        if (!wp_nav->get_wp_destination_loc(default_loc)) {
            // this should never happen
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }

    // get waypoint's location from command and send to wp_nav
    Location target_loc;
    // an arc is only flown from a start the mission defines, otherwise the leg is straight
    const float arc_rad = (cmd.id == MAV_CMD_NAV_ARC_WAYPOINT && mission.nav_cmd_follows_prev()) ? cmd.get_arc_angle_rad() : 0.0f;
    if (!get_loc_from_cmd(cmd, default_loc, target_loc) || !wp_start(target_loc, arc_rad)) {
        // failure to get the location or set next destination can only be because of missing terrain data or unhealthy rangefinder
        copter.failsafe_terrain_on_event();
        return;
    }

    // this will be used to remember the time in millis after we reach or pass the WP.
    loiter_time = 0;
    // this is the delay, stored in seconds
    if (cmd.id == MAV_CMD_NAV_ARC_WAYPOINT) {
        loiter_time_max = 0;
    } else {
        loiter_time_max = cmd.p1;
    }

    // set next destination if necessary
    if (!set_next_wp(cmd, target_loc)) {
        // failure to set next destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return;
    }
}

// checks the next mission command and adds it as a destination if necessary
// supports both straight line and spline waypoints
// cmd should be the current command
// default_loc should be the destination from the current_cmd but corrected for cases where user set lat, lon or alt to zero
// returns true on success, false on failure which should only happen due to a failure to retrieve terrain data
bool ModeAuto::set_next_wp(const AP_Mission::Mission_Command& current_cmd, const Location &default_loc)
{
    // Do not add the next WP if the current command includes a delay (p1 > 0).
    // Only MAV_CMD_NAV_WAYPOINT and MAV_CMD_NAV_SPLINE_WAYPOINT use p1 as a delay.
    if (current_cmd.p1 > 0 && (current_cmd.id == MAV_CMD_NAV_WAYPOINT || current_cmd.id == MAV_CMD_NAV_SPLINE_WAYPOINT)) {
        return true;
    }

    // do not add next wp if there are no more navigation commands
    AP_Mission::Mission_Command next_cmd;
    if (!mission.get_next_nav_cmd(current_cmd.index+1, next_cmd)) {
        return true;
    }

    // whether vehicle should stop at the target position depends upon the next command
    switch (next_cmd.id) {
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_LAND:
        // ensure landing alt is zero so it is populated from the current altitude
        next_cmd.content.location.alt = 0;
        FALLTHROUGH;
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_LOITER_UNLIM:
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
#endif
    case MAV_CMD_NAV_LOITER_TIME: {
        Location dest_loc;
        Location next_dest_loc;
        if (!get_loc_from_cmd(current_cmd, default_loc, dest_loc) ||
            !get_loc_from_cmd(next_cmd, dest_loc, next_dest_loc)) {
            return false;
        }
        return wp_nav->set_wp_destination_next_loc(next_dest_loc);
    }
    case MAV_CMD_NAV_SPLINE_WAYPOINT: {
        // get spline's location and next location from command and send to wp_nav
        Location next_dest_loc, next_next_dest_loc;
        bool next_next_dest_loc_is_spline;
        if (!get_spline_from_cmd(next_cmd, default_loc, next_dest_loc, next_next_dest_loc, next_next_dest_loc_is_spline)) {
            return false;
        }
        return wp_nav->set_spline_destination_next_loc(next_dest_loc, next_next_dest_loc, next_next_dest_loc_is_spline);
    }
    case MAV_CMD_NAV_ARC_WAYPOINT: {
        Location dest_loc;
        Location next_dest_loc;
        if (!get_loc_from_cmd(current_cmd, default_loc, dest_loc) ||
            !get_loc_from_cmd(next_cmd, dest_loc, next_dest_loc)) {
            return false;
        }
        const float arc_angle_rad = next_cmd.get_arc_angle_rad();
        return wp_nav->set_wp_destination_next_loc(next_dest_loc, arc_angle_rad);
    }
    case MAV_CMD_NAV_LOITER_TURNS:
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_TAKEOFF:
        // always stop for RTL and takeoff commands
    default:
        // for unsupported commands it is safer to stop
        break;
    }

    return true;
}

// do_land - initiate landing procedure
void ModeAuto::do_land(const AP_Mission::Mission_Command& cmd)
{
    // To-Do: check if we have already landed

    // if location provided we fly to that location at the default location's altitude
    if (cmd.content.location.lat != 0 || cmd.content.location.lng != 0) {
        // set state to fly to location
        land_state = LandState::FlyToLocation;

        // calculate default location used when alt is zero
        Location default_loc = copter.current_loc;
        subtract_pos_offsets(default_loc);

        // use previous waypoint destination as default if available
        if (wp_nav->is_active() && wp_nav->reached_wp_destination()) {
            if (!wp_nav->get_wp_destination_loc(default_loc)) {
                // this should never happen
                INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            }
        }

        // ensure landing alt is zero so it is populated from the default location's altitude
        AP_Mission::Mission_Command cmd_alt_zero = cmd;
        cmd_alt_zero.content.location.alt = 0;

        // get location from command and send to wp_nav
        Location target_loc;
        if (!get_loc_from_cmd(cmd_alt_zero, default_loc, target_loc) || !wp_start(target_loc)) {
            // failure to get location or set next destination can only be because of missing terrain data
            copter.failsafe_terrain_on_event();
            return;
        }
    } else {
        // set landing state
        land_state = LandState::Descending;

        // initialise landing controller
        land_start();
    }
}

// do_loiter_unlimited - start loitering with no end conditions
// note: caller should set yaw_mode
bool ModeAuto::do_loiter_unlimited(const AP_Mission::Mission_Command& cmd)
{
    // calculate default location used when lat, lon or alt is zero
    Location default_loc = copter.current_loc;

    // subtract position offsets
    subtract_pos_offsets(default_loc);

    // use previous waypoint destination as default if available
    if (wp_nav->is_active() && wp_nav->reached_wp_destination()) {
        if (!wp_nav->get_wp_destination_loc(default_loc)) {
            // this should never happen
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }

    // get location from command and send to wp_nav
    Location target_loc;
    if (!get_loc_from_cmd(cmd, default_loc, target_loc) || !wp_start(target_loc)) {
        // failure to get location or set next destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return false;
    }

    return true;
}

// do_circle - initiate moving in a circle
void ModeAuto::do_circle(const AP_Mission::Mission_Command& cmd)
{
    // calculate default location used when lat, lon or alt is zero
    Location default_loc = copter.current_loc;

    // subtract position offsets
    subtract_pos_offsets(default_loc);

    Location circle_center;
    if (!get_loc_from_cmd(cmd, default_loc, circle_center)) {
        // failure to get location can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return;
    }

    // calculate radius
    uint16_t radius_m = HIGHBYTE(cmd.p1); // circle radius held in high byte of p1
    if (cmd.id == MAV_CMD_NAV_LOITER_TURNS &&
        cmd.type_specific_bits & (1U << 0)) {
        // special storage handling allows for larger radii
        radius_m *= 10;
    }

    // true if circle should be ccw
    const bool circle_direction_ccw = cmd.content.location.loiter_ccw;

    // signed number of turns for the S-curve orbit (sign selects direction, matching arc waypoints)
    circle.turns_signed = (circle_direction_ccw ? -1.0f : 1.0f) * cmd.get_loiter_turns();

    // move to edge of circle (verify_circle) will ensure we begin circling once we reach the edge
    circle_movetoedge_start(circle_center, radius_m);
}

// do_loiter_time - initiate loitering at a point for a given time period
// note: caller should set yaw_mode
void ModeAuto::do_loiter_time(const AP_Mission::Mission_Command& cmd)
{
    // re-use loiter unlimited
    if (!do_loiter_unlimited(cmd)) {
        return;
    }

    // setup loiter timer
    loiter_time     = 0;
    loiter_time_max = cmd.p1;     // units are (seconds)
}

// do_loiter_alt - initiate loitering at a point until a given altitude is reached
// note: caller should set yaw_mode
void ModeAuto::do_loiter_to_alt(const AP_Mission::Mission_Command& cmd)
{
    // re-use loiter unlimited
    if (!do_loiter_unlimited(cmd)) {
        return;
    }

    // if we aren't navigating to a location then we have to adjust
    // altitude for current location
    Location target_loc(cmd.content.location);
    if (target_loc.lat == 0 && target_loc.lng == 0) {
        target_loc.lat = copter.current_loc.lat;
        target_loc.lng = copter.current_loc.lng;
    }

    if (!target_loc.get_alt_m(Location::AltFrame::ABOVE_HOME, loiter_to_alt.alt_m)) {
        loiter_to_alt.reached_destination_xy = true;
        loiter_to_alt.reached_alt = true;
        gcs().send_text(MAV_SEVERITY_INFO, "bad do_loiter_to_alt");
        return;
    }
    loiter_to_alt.reached_destination_xy = false;
    loiter_to_alt.loiter_start_done = false;
    loiter_to_alt.reached_alt = false;
    loiter_to_alt.alt_error_m = 0;
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    loiter_to_alt.initial_alt_error_m = copter.current_loc.alt * 0.01 - loiter_to_alt.alt_m;
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // set submode
    set_submode(SubMode::LOITER_TO_ALT);
}

// do_spline_wp - initiate move to next waypoint
void ModeAuto::do_spline_wp(const AP_Mission::Mission_Command& cmd)
{
    // calculate default location used when lat, lon or alt is zero
    Location default_loc = copter.current_loc;

    // subtract position offsets
    subtract_pos_offsets(default_loc);

    if (wp_nav->is_active() && wp_nav->reached_wp_destination()) {
        if (!wp_nav->get_wp_destination_loc(default_loc)) {
            // this should never happen
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }

    // get spline's location and next location from command and send to wp_nav
    Location dest_loc, next_dest_loc;
    bool next_dest_loc_is_spline;
    if (!get_spline_from_cmd(cmd, default_loc, dest_loc, next_dest_loc, next_dest_loc_is_spline)) {
        copter.failsafe_terrain_on_event();
        return;
    }
    // a spline is only flown from a start the mission defines, otherwise the leg is straight
    const bool dest_set = mission.nav_cmd_follows_prev() ?
        wp_nav->set_spline_destination_loc(dest_loc, next_dest_loc, next_dest_loc_is_spline) :
        wp_nav->set_wp_destination_loc(dest_loc);
    if (!dest_set) {
        // failure to set destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return;
    }

    // this will be used to remember the time in millis after we reach or pass the WP.
    loiter_time = 0;
    // this is the delay, stored in seconds
    loiter_time_max = cmd.p1;

    // set next destination if necessary
    if (!set_next_wp(cmd, dest_loc)) {
        // failure to set next destination can only be because of missing terrain data
        copter.failsafe_terrain_on_event();
        return;
    }

    // initialise yaw
    // To-Do: reset the yaw only when the previous navigation command is not a WP.  this would allow removing the special check for ROI
    if (auto_yaw.mode() != AutoYaw::Mode::ROI && !(auto_yaw.mode() == AutoYaw::Mode::FIXED && copter.g.wp_yaw_behavior == Copter::WPYawBehavior::NONE)) {
        auto_yaw.set_mode_to_default(false);
    }

    // set submode
    set_submode(SubMode::WP);
}

// calculate locations required to build a spline curve from a mission command
// dest_loc is populated from cmd's location using default_loc in cases where the lat and lon or altitude is zero
// next_dest_loc and nest_dest_loc_is_spline is filled in with the following navigation command's location if it exists.  If it does not exist it is set to the dest_loc and false
bool ModeAuto::get_spline_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc, Location& dest_loc, Location& next_dest_loc, bool& next_dest_loc_is_spline)
{
    if (!get_loc_from_cmd(cmd, default_loc, dest_loc)) {
        return false;
    }

    // Only location-bearing commands can be used as the next spline control point.
    AP_Mission::Mission_Command temp_cmd;
    if (cmd.p1 == 0 &&
        mission.get_next_nav_cmd(cmd.index+1, temp_cmd) &&
        AP_Mission::cmd_has_location(temp_cmd.id)) {
        if (!get_loc_from_cmd(temp_cmd, dest_loc, next_dest_loc)) {
            return false;
        }
        next_dest_loc_is_spline = temp_cmd.id == MAV_CMD_NAV_SPLINE_WAYPOINT;
    } else {
        next_dest_loc = dest_loc;
        next_dest_loc_is_spline = false;
    }

    return true;
}

#if AC_NAV_GUIDED
// do_nav_guided_enable - initiate accepting commands from external nav computer
void ModeAuto::do_nav_guided_enable(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.p1 > 0) {
        // start guided within auto
        nav_guided_start();
    }
}

// do_guided_limits - pass guided limits to guided controller
void ModeAuto::do_guided_limits(const AP_Mission::Mission_Command& cmd)
{
    copter.mode_guided.limit_set(
        cmd.p1 * 1000, // convert seconds to ms
        cmd.content.guided_limits.alt_min,
        cmd.content.guided_limits.alt_max,
        cmd.content.guided_limits.horiz_max);
}
#endif  // AC_NAV_GUIDED

// do_nav_delay - Delay the next navigation command
void ModeAuto::do_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    nav_delay_time_start_ms = millis();

    if (cmd.content.nav_delay.seconds > 0) {
        // relative delay
        nav_delay_time_max_ms = cmd.content.nav_delay.seconds * 1000; // convert seconds to milliseconds
    } else {
        // absolute delay to utc time
#if AP_RTC_ENABLED
        nav_delay_time_max_ms = AP::rtc().get_time_utc(cmd.content.nav_delay.hour_utc, cmd.content.nav_delay.min_utc, cmd.content.nav_delay.sec_utc, 0);
#else
        nav_delay_time_max_ms = 0;
#endif
    }
    gcs().send_text(MAV_SEVERITY_INFO, "Delaying %u sec", (unsigned)(nav_delay_time_max_ms/1000));
}

#if AP_EXTERNAL_BINDING_ENABLED
// start accepting position, velocity and acceleration targets from lua scripts
void ModeAuto::do_nav_script_time(const AP_Mission::Mission_Command& cmd)
{
    // call regular guided flight mode initialisation
    if (copter.mode_guided.init(true)) {
        nav_scripting.done = false;
        nav_scripting.id++;
        nav_scripting.start_ms = millis();
        nav_scripting.command = cmd.content.nav_script_time.command;
        nav_scripting.timeout_s = cmd.content.nav_script_time.timeout_s;
        nav_scripting.arg1 = cmd.content.nav_script_time.arg1.get();
        nav_scripting.arg2 = cmd.content.nav_script_time.arg2.get();
        nav_scripting.arg3 = cmd.content.nav_script_time.arg3;
        nav_scripting.arg4 = cmd.content.nav_script_time.arg4;
        set_submode(SubMode::NAV_SCRIPT_TIME);
    } else {
        // for safety we set nav_scripting to done to protect against the mission getting stuck
        nav_scripting.done = true;
    }
}
#endif

// start maintaining an attitude for a specified time
void ModeAuto::do_nav_attitude_time(const AP_Mission::Mission_Command& cmd)
{
    // copy command arguments into local structure
    nav_attitude_time.roll_deg = cmd.content.nav_attitude_time.roll_deg;
    nav_attitude_time.pitch_deg = cmd.content.nav_attitude_time.pitch_deg;
    nav_attitude_time.yaw_deg = cmd.content.nav_attitude_time.yaw_deg;
    nav_attitude_time.climb_rate_ms = cmd.content.nav_attitude_time.climb_rate;
    nav_attitude_time.start_ms = AP_HAL::millis();
    set_submode(SubMode::NAV_ATTITUDE_TIME);
}

/********************************************************************************/
// Condition (May) commands
/********************************************************************************/

void ModeAuto::do_wait_delay(const AP_Mission::Mission_Command& cmd)
{
    condition_start = millis();
    condition_value = cmd.content.delay.seconds * 1000;     // convert seconds to milliseconds
}

void ModeAuto::do_within_distance(const AP_Mission::Mission_Command& cmd)
{
    condition_value  = cmd.content.distance.meters;
}

void ModeAuto::do_yaw(const AP_Mission::Mission_Command& cmd)
{
    auto_yaw.set_fixed_yaw_rad(
        radians(cmd.content.yaw.angle_deg),
        radians(cmd.content.yaw.turn_rate_dps),
        cmd.content.yaw.direction,
        cmd.content.yaw.relative_angle > 0);
}

/********************************************************************************/
// Do (Now) commands
/********************************************************************************/

void ModeAuto::do_change_speed(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.content.speed.target_ms > 0) {
        switch (cmd.content.speed.speed_type) {
        case SPEED_TYPE_CLIMB_SPEED:
            copter.wp_nav->set_speed_up_ms(cmd.content.speed.target_ms);
            desired_speed_override_ms.up = cmd.content.speed.target_ms;
            break;
        case SPEED_TYPE_DESCENT_SPEED:
            copter.wp_nav->set_speed_down_ms(cmd.content.speed.target_ms);
            desired_speed_override_ms.down = cmd.content.speed.target_ms;
            break;
        case SPEED_TYPE_AIRSPEED:
        case SPEED_TYPE_GROUNDSPEED:
            copter.wp_nav->set_speed_NE_ms(cmd.content.speed.target_ms);
            desired_speed_override_ms.xy = cmd.content.speed.target_ms;
            break;
        }
    }
}

void ModeAuto::do_set_home(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.p1 == 1 || !cmd.content.location.initialised()) {
        if (!copter.set_home_to_current_location(false)) {
            // ignore failure
        }
    } else {
        if (!copter.set_home(cmd.content.location, false)) {
            // ignore failure
        }
    }
}

// do_roi - starts actions required by MAV_CMD_DO_SET_ROI
//          this involves either moving the camera to point at the ROI (region of interest)
//          and possibly rotating the copter to point at the ROI if our mount type does not support a yaw feature
// TO-DO: add support for other features of MAV_CMD_DO_SET_ROI including pointing at a given waypoint
void ModeAuto::do_roi(const AP_Mission::Mission_Command& cmd)
{
    auto_yaw.set_roi(cmd.content.location);
}

#if HAL_MOUNT_ENABLED
// point the camera to a specified angle
void ModeAuto::do_mount_control(const AP_Mission::Mission_Command& cmd)
{
    // if vehicle has a camera mount but it doesn't do pan control then yaw the entire vehicle instead
    if ((copter.camera_mount.get_mount_type() != AP_Mount::Type::None) &&
        !copter.camera_mount.has_pan_control()) {
        // Per the handler in AP_Mount, DO_MOUNT_CONTROL yaw angle is in body frame, which is
        // equivalent to an offset to the current yaw demand.
        auto_yaw.set_yaw_angle_offset_deg(cmd.content.mount_control.yaw);
    }
    // pass the target angles to the camera mount
    copter.camera_mount.set_angle_target(cmd.content.mount_control.roll, cmd.content.mount_control.pitch, cmd.content.mount_control.yaw, false);
}
#endif  // HAL_MOUNT_ENABLED

#if AP_WINCH_ENABLED
// control winch based on mission command
void ModeAuto::do_winch(const AP_Mission::Mission_Command& cmd)
{
    // Note: we ignore the gripper num parameter because we only support one gripper
    switch (cmd.content.winch.action) {
        case WINCH_RELAXED:
            g2.winch.relax();
            break;
        case WINCH_RELATIVE_LENGTH_CONTROL:
            g2.winch.release_length(cmd.content.winch.release_length);
            break;
        case WINCH_RATE_CONTROL:
            g2.winch.set_desired_rate(cmd.content.winch.release_rate);
            break;
        default:
            // do nothing
            break;
    }
}
#endif

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
// do_payload_place - initiate placing procedure
void ModeAuto::do_payload_place(const AP_Mission::Mission_Command& cmd)
{
    // if location provided we fly to that location first
    if (cmd.content.location.lat != 0 || cmd.content.location.lng != 0 || cmd.content.location.alt != 0) {
        // set state to fly to location
        payload_place.state = PayloadPlace::State::FlyToLocation;

        // calculate default location used when lat, lon or alt is zero
        Location default_loc = copter.current_loc;
        subtract_pos_offsets(default_loc);

        // use previous waypoint destination as default if available
        if (wp_nav->is_active() && wp_nav->reached_wp_destination()) {
            if (!wp_nav->get_wp_destination_loc(default_loc)) {
                // this should never happen
                INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            }
        }

        // get location from command and send to wp_nav
        Location target_loc;
        if (!get_loc_from_cmd(cmd, default_loc, target_loc) || !wp_start(target_loc)) {
            // failure to get location or set next destination can only be because of missing terrain data
            copter.failsafe_terrain_on_event();
            return;
        }
    } else {
        // initialise placing controller
        payload_place.start_descent();
    }
    payload_place.descent_max_m = cmd.p1 * 0.01;

    // set submode
    set_submode(SubMode::NAV_PAYLOAD_PLACE);
}
#endif  // AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED

// do_RTL - start Return-to-Launch
void ModeAuto::do_RTL(void)
{
    // start rtl in auto flight mode
    rtl_start();
}

/********************************************************************************/
// Verify Nav (Must) commands
/********************************************************************************/

// verify_takeoff - check if we have completed the takeoff
bool ModeAuto::verify_takeoff(const AP_Mission::Mission_Command& cmd)
{
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    AP_Mission::ItemProgress progress;
    auto_takeoff.get_progress(progress);
    mission.set_item_progress(cmd.index, progress);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

#if AP_LANDINGGEAR_ENABLED
    // if we have reached our destination
    if (auto_takeoff.complete) {
        // retract the landing gear
        copter.landinggear.retract_after_takeoff();
    }
#endif

    return auto_takeoff.complete;
}

// verify_land - returns true if landing has been completed
bool ModeAuto::verify_land(const AP_Mission::Mission_Command& cmd)
{
    bool retval = false;

    switch (land_state) {
        case LandState::FlyToLocation:
            // check if we've reached the location
            if (copter.wp_nav->reached_wp_destination()) {
                // initialise landing controller
                land_start();

                // advance to next state
                land_state = LandState::Descending;
            }
            break;

        case LandState::Descending:
            // rely on THROTTLE_LAND mode to correctly update landing status
            retval = copter.ap.land_complete && (motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE);
            if (retval && !mission.continue_after_land_check_for_takeoff() && copter.motors->armed()) {
                /*
                  we want to stop mission processing on land
                  completion. Disarm now, then return false. This
                  leaves mission state machine in the current NAV_LAND
                  mission item. After disarming the mission will reset
                */
                copter.arming.disarm(AP_Arming::Method::LANDED);
                retval = false;
            }
            break;

        default:
            // this should never happen
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            retval = true;
            break;
    }

    // after the state machine, so the progress matches the state the
    // target is reported for
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    {
        AP_Mission::ItemProgress progress;
        if (land_state == LandState::FlyToLocation) {
            get_wp_progress(progress);
        } else {
            get_descent_progress(progress, land_descent_start_alt_m);
        }
        mission.set_item_progress(cmd.index, progress);
    }
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // true is returned if we've successfully landed
    return retval;
}

#if AC_PAYLOAD_PLACE_ENABLED
// verify_payload_place - returns true if placing has been completed
bool PayloadPlace::verify()
{
    switch (state) {
    case State::FlyToLocation:
    case State::Descent_Start:
    case State::Descent:
    case State::Release:
    case State::Releasing:
    case State::Delay:
    case State::Ascent_Start:
    case State::Ascent:
        return false;
    case State::Done:
        return true;
    }
    // should never get here
    return true;
}
#endif

bool ModeAuto::verify_loiter_unlimited(const AP_Mission::Mission_Command& cmd)
{
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // only the approach to the loiter point has an end to report
    AP_Mission::ItemProgress progress;
    if (!copter.wp_nav->reached_wp_destination()) {
        get_wp_progress(progress);
    }
    mission.set_item_progress(cmd.index, progress);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    return false;
}

// verify_loiter_time - check if we have loitered long enough
bool ModeAuto::verify_loiter_time(const AP_Mission::Mission_Command& cmd)
{
    // return immediately if we haven't reached our destination
    if (!copter.wp_nav->reached_wp_destination()) {
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        set_item_progress_wp_distance(cmd);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        return false;
    }

    // start our loiter timer
    if ( loiter_time == 0 ) {
        loiter_time = millis();
    }

    const uint32_t loiter_time_elapsed_s = (millis() - loiter_time) / 1000;
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    mission.set_item_progress_time_elapsed(cmd.index, loiter_time_elapsed_s, loiter_time_max);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // check if loiter timer has run out
    if (loiter_time_elapsed_s >= loiter_time_max) {
        gcs().send_text(MAV_SEVERITY_INFO, "Reached command #%i",cmd.index);
        return true;
    }

    return false;
}

// verify_loiter_to_alt - check if we have reached both destination
// (roughly) and altitude (precisely)
bool ModeAuto::verify_loiter_to_alt(const AP_Mission::Mission_Command& cmd)
{
    if (loiter_to_alt.reached_destination_xy &&
        loiter_to_alt.reached_alt) {
        return true;
    }

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // Copter nav flies a straight line in 3D space to get to the Loiter Alt
    // waypoint (it doesn't fly to the xy pos then ascend/descend).
    const Vector2f vector_m = Vector2f(copter.wp_nav->get_wp_distance_to_destination_m(), (copter.current_loc.alt * 0.01 - loiter_to_alt.alt_m));
    const float distance_m = vector_m.length();
    const float leg_m = (copter.wp_nav->get_wp_leg_destination_NED_m().xy() - copter.wp_nav->get_wp_leg_origin_NED_m().xy()).tofloat().length();
    const float total_m = Vector2f(leg_m, loiter_to_alt.initial_alt_error_m).length();
    mission.set_item_progress_distance_remaining(cmd.index, distance_m, total_m);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    return false;
}

// verify_RTL - return true once RTL has completed successfully
// do_RTL should have been called once first to initialise all variables
bool ModeAuto::verify_RTL()
{
    return copter.mode_rtl.is_complete();
}

/********************************************************************************/
// Verify Condition (May) commands
/********************************************************************************/

bool ModeAuto::verify_wait_delay()
{
    if (millis() - condition_start > (uint32_t)MAX(condition_value,0)) {
        condition_value = 0;
        return true;
    }
    return false;
}

bool ModeAuto::verify_within_distance()
{
    if (wp_distance_m() < MAX(condition_value,0)) {
        condition_value = 0;
        return true;
    }
    return false;
}

// verify_yaw - return true if we have reached the desired heading
bool ModeAuto::verify_yaw()
{
    // make sure still in fixed yaw mode, the waypoint controller often retakes control of yaw as it executes a new waypoint command
    auto_yaw.set_mode(AutoYaw::Mode::FIXED);

    // check if we have reached the target heading
    return auto_yaw.reached_fixed_yaw_target();
}

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
// report the distance remaining to the waypoint controller's destination
// as a part of the leg it is flying from its origin
void ModeAuto::set_item_progress_wp_distance(const AP_Mission::Mission_Command& cmd)
{
    AP_Mission::ItemProgress progress;
    get_wp_progress(progress);
    mission.set_item_progress(cmd.index, progress);
}
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

// verify_nav_wp - check if we have reached the next way point
bool ModeAuto::verify_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    // check if we have reached the waypoint
    if ( !copter.wp_nav->reached_wp_destination() ) {
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        set_item_progress_wp_distance(cmd);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        return false;
    }

    // start timer if necessary
    if (loiter_time == 0) {
        loiter_time = millis();
        if (loiter_time_max > 0) {
            // play a tone
            AP_Notify::events.waypoint_complete = 1;
        }
    }

    const uint32_t loiter_time_elapsed_s = (millis() - loiter_time) / 1000;

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // only publish progress if we have a loiter time defined
    if (loiter_time_max > 0) {
        mission.set_item_progress_time_elapsed(cmd.index, loiter_time_elapsed_s, loiter_time_max);
    }
#endif //AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // check if timer has run out
    if (loiter_time_elapsed_s >= loiter_time_max) {
        if (loiter_time_max == 0) {
            // play a tone
            AP_Notify::events.waypoint_complete = 1;
        }
        gcs().send_text(MAV_SEVERITY_INFO, "Reached command #%i",cmd.index);
        return true;
    }
    return false;
}

// verify_circle - check if we have circled the point enough
bool ModeAuto::verify_circle(const AP_Mission::Mission_Command& cmd)
{
    // check if we've reached the edge
    if (_mode == SubMode::CIRCLE_MOVE_TO_EDGE) {
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        // record the approach before circle_start() replaces it with the orbit leg
        set_item_progress_wp_distance(cmd);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        if (copter.wp_nav->reached_wp_destination()) {
            // start circling
            circle_start();
        }
        return false;
    }

    if (!is_positive(circle.radius_m)) {
        // radius-0 panorama: position is held while the yaw target slews through the requested
        // turns.  The elapsed angle is counted here rather than read back from the yaw
        // controller, so anything that takes the heading away, such as an ROI, pilot yaw or
        // weathervaning, changes where the aircraft points without changing how long the
        // command runs.  AC_Circle's angle counter behaved the same way
        const float angle_swept_rad = circle.panorama_rate_rads * (millis() - circle.panorama_start_ms) * 0.001;
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        mission.set_item_progress_count_completed(cmd.index, angle_swept_rad / M_2PI, fabsf(circle.turns_signed));
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        return angle_swept_rad >= fabsf(circle.turns_signed) * M_2PI;
    }

    // report each whole turn as it is completed.  The angle comes from the orbit leg itself, so
    // it tracks the path actually flown rather than an independently integrated rate
    const float turns_completed = copter.wp_nav->get_circle_angle_covered_rad() / M_2PI;
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    mission.set_item_progress_count_completed(cmd.index, turns_completed, fabsf(circle.turns_signed));
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    const uint16_t turns_done = turns_completed;
    if (turns_done > circle.turns_reported) {
        circle.turns_reported = turns_done;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: circled %u/%.1f turns",
                      (unsigned)turns_done, (double)fabsf(circle.turns_signed));
    }

    // the orbit is a single S-curve leg spanning all requested turns; it is complete
    // once that leg finishes
    return copter.wp_nav->reached_wp_destination();
}

// verify_spline_wp - check if we have reached the next way point using spline
bool ModeAuto::verify_spline_wp(const AP_Mission::Mission_Command& cmd)
{
    // check if we have reached the waypoint
    if ( !copter.wp_nav->reached_wp_destination() ) {
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        set_item_progress_wp_distance(cmd);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
        return false;
    }

    // start timer if necessary
    if (loiter_time == 0) {
        loiter_time = millis();
    }

#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // only publish progress if we have a loiter time defined
    if (loiter_time_max > 0) {
        mission.set_item_progress_time_elapsed(cmd.index, (millis() - loiter_time) / 1000, loiter_time_max);
    }
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // check if timer has run out
    if (((millis() - loiter_time) / 1000) >= loiter_time_max) {
        gcs().send_text(MAV_SEVERITY_INFO, "Reached command #%i",cmd.index);
        return true;
    }
    return false;
}

#if AC_NAV_GUIDED
// verify_nav_guided - check if we have breached any limits
bool ModeAuto::verify_nav_guided_enable(const AP_Mission::Mission_Command& cmd)
{
    // if disabling guided mode then immediately return true so we move to next command
    if (cmd.p1 == 0) {
        return true;
    }

    // check time and position limits
    return copter.mode_guided.limit_check();
}
#endif  // AC_NAV_GUIDED

// verify_nav_delay - check if we have waited long enough
bool ModeAuto::verify_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    const uint32_t delay_time_elapsed_ms = millis() - nav_delay_time_start_ms;
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    mission.set_item_progress_time_elapsed(
        cmd.index,
        delay_time_elapsed_ms / 1000.0f,
        nav_delay_time_max_ms / 1000.0f
    );
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    if (delay_time_elapsed_ms > nav_delay_time_max_ms) {
        nav_delay_time_max_ms = 0;
        return true;
    }
    return false;
}

#if AP_EXTERNAL_BINDING_ENABLED
// check if verify_nav_script_time command has completed
bool ModeAuto::verify_nav_script_time(const AP_Mission::Mission_Command& cmd)
{
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    // the timeout is the longest the command can take
    AP_Mission::ItemProgress progress;
    if (nav_scripting.timeout_s > 0) {
        progress.set_time_elapsed((AP_HAL::millis() - nav_scripting.start_ms) * 0.001f, nav_scripting.timeout_s);
    }
    mission.set_item_progress(cmd.index, progress);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED

    // if done or timeout then return true
    if (nav_scripting.done ||
        ((nav_scripting.timeout_s > 0) &&
         (AP_HAL::millis() - nav_scripting.start_ms) > (nav_scripting.timeout_s * 1000))) {
        return true;
    }
    return false;
}
#endif

// check if nav_attitude_time command has completed
bool ModeAuto::verify_nav_attitude_time(const AP_Mission::Mission_Command& cmd)
{
#if AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    mission.set_item_progress_time_elapsed(cmd.index, (AP_HAL::millis() - nav_attitude_time.start_ms) * 0.001f, cmd.content.nav_attitude_time.time_sec);
#endif // AP_MAVLINK_MAV_MSG_NAV_CONTROLLER_PROGRESS_ENABLED
    return ((AP_HAL::millis() - nav_attitude_time.start_ms) > (cmd.content.nav_attitude_time.time_sec * 1000));
}

// pause - Prevent aircraft from progressing along the track
bool ModeAuto::pause()
{
    // do not pause unless progressing along a wp_nav leg: the circle orbit and the move-to-edge
    // leg are S-curve legs like WP, so they pause the same way
    const bool wp_leg_active = (_mode == SubMode::WP) || (_mode == SubMode::CIRCLE_MOVE_TO_EDGE) || (_mode == SubMode::CIRCLE);
    if (!wp_leg_active || wp_nav->reached_wp_destination()) {
        return false;
    }

    wp_nav->set_pause();
    return true;
}

// resume - Allow aircraft to progress along the track
bool ModeAuto::resume()
{
    wp_nav->set_resume();
    return true;
}

bool ModeAuto::paused() const
{
    return (wp_nav != nullptr) && wp_nav->paused();
}

/*
  get a height above ground estimate for landing
 */
float ModeAuto::get_alt_above_ground_m() const
{
    // Only override if in landing submode
    if (_mode == SubMode::LAND) {
        // Rangefinder takes priority
        float alt_above_ground_m;
        if (copter.get_rangefinder_height_interpolated_m(alt_above_ground_m)) {
            return alt_above_ground_m;
        }

        // Take land altitude from command
        const AP_Mission::Mission_Command& cmd = mission.get_current_nav_cmd();
        switch (cmd.id) {
        case MAV_CMD_NAV_VTOL_LAND:
        case MAV_CMD_NAV_LAND: {
            if (cmd.content.location.lat != 0 || cmd.content.location.lng != 0) {
                // If land location is valid return height above it
                ftype dist_m;
                if (copter.current_loc.get_height_above(cmd.content.location, dist_m)) {
                    return dist_m;
                }
            }
            break;
        }

        default:
            // Really should not end up here as were in SubMode land
            break;
        }
    }

    // Use default method
    return Mode::get_alt_above_ground_m();
}

#endif
