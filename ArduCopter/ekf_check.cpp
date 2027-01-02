#include "Copter.h"

/**
 *
 * Detects failures of the ekf or inertial nav system triggers an alert
 * to the pilot and helps take countermeasures
 *
 */

#ifndef EKF_CHECK_ITERATIONS_MAX
 # define EKF_CHECK_ITERATIONS_MAX          10      // 1 second (ie. 10 iterations at 10hz) of bad variances signals a failure
#endif

#ifndef EKF_CHECK_POS_LOST_ITERATIONS
 # define EKF_CHECK_POS_LOST_ITERATIONS     5       // 0.5 s without a position the mode needs signals a failure: the EKF has waited out its own timeouts before it gives the position up
#endif

#ifndef EKF_CHECK_WARNING_TIME
 # define EKF_CHECK_WARNING_TIME            (30*1000)   // warning text messages are sent to ground no more than every 30 seconds
#endif

#ifndef EKF_FAILSAFE_RESTORE_DELAY_MS
 # define EKF_FAILSAFE_RESTORE_DELAY_MS     1000        // checks passing with the pilot hands-off this long before the previous mode is restored: flow aiding restarted in flight is within a median 0.8 m/s of GPS after 1 s (3.2 m/s after 0.5 s, 25 throws)
#endif

#ifndef EKF_FAILSAFE_RESTORE_MAX
 # define EKF_FAILSAFE_RESTORE_MAX          3           // restores allowed in EKF_FAILSAFE_RESTORE_WINDOW_MS, bounding a failsafe and restore cycle
#endif

#ifndef EKF_FAILSAFE_RESTORE_WINDOW_MS
 # define EKF_FAILSAFE_RESTORE_WINDOW_MS    60000       // a flight in patchy light can fail over many times, so the restores are counted over a minute rather than a flight
#endif

////////////////////////////////////////////////////////////////////////////////
// EKF_check structure
////////////////////////////////////////////////////////////////////////////////
static struct {
    uint8_t fail_count;         // number of iterations ekf or dcm have been out of tolerances
    bool lane_switch_requested; // true once the failing checks have asked the EKF for a lane switch, until a check passes
    bool bad_variance;          // true if ekf should be considered untrusted (fail_count has exceeded EKF_CHECK_ITERATIONS_MAX)
    bool has_ever_passed;       // true if the ekf checks have ever passed
    uint32_t last_warn_time;    // system time of last warning in milliseconds.  Used to throttle text warnings sent to GCS
    bool restore_pending;       // true if the failsafe changed mode and restore_mode may be restored
    Mode::Number restore_mode;  // mode the failsafe changed from
    uint32_t restore_start_ms;  // system time the conditions for a restore were last met continuously from, 0 if not met
    uint32_t restore_times_ms[EKF_FAILSAFE_RESTORE_MAX]; // system time of the last restores, 0 where none was made since arming
    uint8_t restore_next;       // index in restore_times_ms of the oldest restore, the one the next replaces
} ekf_check_state;

// ekf_check - detects if ekf variance are out of tolerance and triggers failsafe
// should be called at 10hz
void Copter::ekf_check()
{
    // ensure EKF_CHECK_ITERATIONS_MAX is at least 7
    static_assert(EKF_CHECK_ITERATIONS_MAX >= 7, "EKF_CHECK_ITERATIONS_MAX must be at least 7");
    // and the lane switch it asks for one iteration before a lost position is acted on needs at least 2
    static_assert(EKF_CHECK_POS_LOST_ITERATIONS >= 2 && EKF_CHECK_POS_LOST_ITERATIONS <= EKF_CHECK_ITERATIONS_MAX, "EKF_CHECK_POS_LOST_ITERATIONS out of range");
    static_assert(EKF_FAILSAFE_RESTORE_MAX >= 1, "EKF_FAILSAFE_RESTORE_MAX must be at least 1");

    // exit immediately if ekf has no origin yet - this assumes the origin can never become unset
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;
    }

    // failsafe mode restores start afresh each flight
    if (!motors->armed()) {
        ekf_check_state.restore_pending = false;
        memset(ekf_check_state.restore_times_ms, 0, sizeof(ekf_check_state.restore_times_ms));
        ekf_check_state.restore_next = 0;
    }

    // return immediately if ekf check is disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        ekf_check_state.fail_count = 0;
        ekf_check_state.bad_variance = false;
        ekf_check_state.restore_pending = false;   // a restore needs the checks
        AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;
        failsafe_ekf_off_event();   // clear failsafe
        return;
    }

    // compare compass and velocity variance vs threshold and also check
    // if we has a position estimate
    const bool over_threshold = ekf_over_threshold();
    const bool has_position = ekf_has_relative_position() || ekf_has_absolute_position();
    const bool checks_passed = !over_threshold && has_position;

    // return if ekf checks have never passed
    ekf_check_state.has_ever_passed |= checks_passed;
    if (!ekf_check_state.has_ever_passed) {
        return;
    }

    // a lost position is acted on sooner than variances over their thresholds, as the EKF has already
    // waited for it
    const uint8_t fail_max = over_threshold ? EKF_CHECK_ITERATIONS_MAX : EKF_CHECK_POS_LOST_ITERATIONS;

    // increment or decrement counters and take action
    if (!checks_passed) {
        // if variances are not yet flagged as bad
        if (!ekf_check_state.bad_variance) {
            // increase counter
            ekf_check_state.fail_count++;
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-2) && over_threshold) {
                // we are two iterations away from declaring an EKF failsafe, ask the EKF if we can reset
                // yaw to resolve the issue
                ahrs.request_yaw_reset();
            }
            if (!ekf_check_state.lane_switch_requested && ekf_check_state.fail_count >= (fail_max-1)) {
                // we are just about to declare a EKF failsafe, ask the EKF if we can
                // change lanes to resolve the issue. Once, as a failure that loses the
                // position part way through has a shorter limit it may already be past
                ekf_check_state.lane_switch_requested = true;
                ahrs.check_lane_switch();
            }
            // if counter above max then trigger failsafe
            if (ekf_check_state.fail_count >= fail_max) {
                // limit count from climbing too high
                ekf_check_state.fail_count = fail_max;
                ekf_check_state.bad_variance = true;
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
                // send message to gcs
                if ((AP_HAL::millis() - ekf_check_state.last_warn_time) > EKF_CHECK_WARNING_TIME) {
                    gcs().send_text(MAV_SEVERITY_CRITICAL,"EKF variance: %s", over_threshold ? "over thresholds" : "position lost");
                    ekf_check_state.last_warn_time = AP_HAL::millis();
                }
                failsafe_ekf_event();
            }
        }
    } else {
        ekf_check_state.lane_switch_requested = false;
        // reduce counter
        if (ekf_check_state.fail_count > 0) {
            ekf_check_state.fail_count--;

            // if variances are flagged as bad and the counter reaches zero then clear flag
            if (ekf_check_state.bad_variance && ekf_check_state.fail_count == 0) {
                ekf_check_state.bad_variance = false;
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_VARIANCE_CLEARED);
                // clear failsafe
                failsafe_ekf_off_event();
            }
        }
    }

    failsafe_ekf_restore_mode();

    // set AP_Notify flags
    AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;

    // To-Do: add ekf variances to extended status
}

// ekf_over_threshold - returns true if the ekf's variance are over the tolerance
bool Copter::ekf_over_threshold()
{
    // use EKF to get variance
    float position_var, vel_var, height_var, tas_variance;
    Vector3f mag_variance;
    variances_valid = ahrs.get_variances_for_configured_backend(vel_var, position_var, height_var, mag_variance, tas_variance);

    if (!variances_valid) {
        return false;
    }

    uint32_t now_us = AP_HAL::micros();
    float dt = (now_us - last_ekf_check_us) * 1e-6f;

    // always update filtered values as this serves the vibration check as well
    position_var = pos_variance_filt.apply(position_var, dt);
    vel_var = vel_variance_filt.apply(vel_var, dt);

    last_ekf_check_us = now_us;

    // return false if disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        return false;
    }

    const float mag_max = fmaxf(fmaxf(mag_variance.x,mag_variance.y),mag_variance.z);

    // return true if two of compass, velocity and position variances are over the threshold OR velocity variance is twice the threshold
    uint8_t over_thresh_count = 0;
    if (mag_max >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    bool optflow_healthy = false;
#if AP_OPTICALFLOW_ENABLED
    optflow_healthy = optflow.healthy();
#endif
    if (!optflow_healthy && (vel_var >= (2.0f * g.fs_ekf_thresh))) {
        over_thresh_count += 2;
    } else if (vel_var >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    if ((position_var >= g.fs_ekf_thresh && over_thresh_count >= 1) || over_thresh_count >= 2) {
        return true;
    }

    return false;
}


// failsafe_ekf_event - perform ekf failsafe
void Copter::failsafe_ekf_event()
{
    // EKF failsafe event has occurred
    failsafe.ekf = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);

    // if disarmed take no action
    if (!motors->armed()) {
        return;
    }

    // set true if ekf failsafe is triggered
    AP_Notify::flags.failsafe_ekf = true;

    // True if no action should be taken
    const bool report_only = g.fs_ekf_action == FS_EKF_Action::REPORT_ONLY;

    // sometimes LAND *does* require GPS so ensure we are in non-GPS land
    const bool landing_with_position = landing_with_GPS();
    if (landing_with_position && !report_only) {
        mode_land.do_not_use_GPS();
    }

    // does this mode require position?
    const bool no_action_in_current_mode = !copter.flightmode->requires_position() && (g.fs_ekf_action != FS_EKF_Action::LAND_EVEN_STABILIZE);

    if (report_only || landing_with_position || no_action_in_current_mode) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF Failsafe");
        return;
    }

    const Mode::Number mode_before = flightmode->mode_number();

    // take action based on fs_ekf_action parameter
    switch ((FS_EKF_Action)g.fs_ekf_action) {
        case FS_EKF_Action::REPORT_ONLY:
            // Should have early returned above
            break;
        case FS_EKF_Action::ALTHOLD:
            // AltHold
            if (failsafe.radio || !set_mode(Mode::Number::ALT_HOLD, ModeReason::EKF_FAILSAFE)) {
                set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
            }
            break;
        case FS_EKF_Action::LAND:
        case FS_EKF_Action::LAND_EVEN_STABILIZE:
        default:
            set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
            break;
    }

    // only a pilot-flown position mode is handed back
    if (mode_before == Mode::Number::LOITER || mode_before == Mode::Number::POSHOLD) {
        ekf_check_state.restore_pending = true;
        ekf_check_state.restore_mode = mode_before;
        ekf_check_state.restore_start_ms = 0;
    }

    gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF Failsafe: changed to %s Mode", flightmode->name());
}

// failsafe_ekf_off_event - actions to take when EKF failsafe is cleared
void Copter::failsafe_ekf_off_event(void)
{
    // return immediately if not in ekf failsafe
    if (!failsafe.ekf) {
        return;
    }

    failsafe.ekf = false;
    if (AP_Notify::flags.failsafe_ekf) {
        AP_Notify::flags.failsafe_ekf = false;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF Failsafe Cleared");
    }
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_RESOLVED);
}

// return to the mode the EKF failsafe changed from once the EKF checks have passed with a position,
// the pilot hands-off and no failsafe active, for EKF_FAILSAFE_RESTORE_DELAY_MS. One attempt per failsafe
void Copter::failsafe_ekf_restore_mode()
{
    if (!ekf_check_state.restore_pending) {
        return;
    }

    // any other mode request since the failsafe, refused or not, means the pilot or another failsafe has
    // taken over, and a landing the failsafe started is never undone
    if (!failsafe_option(FailsafeOption::EKF_RESTORE_MODE) || ap.land_complete ||
        flightmode->mode_number() == Mode::Number::LAND ||
        _last_reason != ModeReason::EKF_FAILSAFE) {
        ekf_check_state.restore_pending = false;
        return;
    }

    const bool hands_off = rc().has_valid_input() &&
                           is_zero(channel_roll->norm_input_dz()) &&
                           is_zero(channel_pitch->norm_input_dz());
    if (any_failsafe_triggered() || ekf_check_state.fail_count != 0 || !position_ok() || !hands_off) {
        ekf_check_state.restore_start_ms = 0;
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (ekf_check_state.restore_start_ms == 0) {
        ekf_check_state.restore_start_ms = now_ms;
        return;
    }
    if (now_ms - ekf_check_state.restore_start_ms < EKF_FAILSAFE_RESTORE_DELAY_MS) {
        return;
    }

    ekf_check_state.restore_pending = false;
    // at most EKF_FAILSAFE_RESTORE_MAX restores in EKF_FAILSAFE_RESTORE_WINDOW_MS, judged now rather than at the
    // failsafe, so a restore that falls due once the oldest has aged out is made
    const uint32_t oldest_restore_ms = ekf_check_state.restore_times_ms[ekf_check_state.restore_next];
    if (oldest_restore_ms != 0 && now_ms - oldest_restore_ms < EKF_FAILSAFE_RESTORE_WINDOW_MS) {
        return;
    }
    if (set_mode(ekf_check_state.restore_mode, ModeReason::EKF_FAILSAFE_RECOVERY)) {
        // never 0, which marks no restore
        ekf_check_state.restore_times_ms[ekf_check_state.restore_next] = MAX(now_ms, 1U);
        ekf_check_state.restore_next = (ekf_check_state.restore_next + 1) % EKF_FAILSAFE_RESTORE_MAX;
        gcs().send_text(MAV_SEVERITY_INFO, "EKF Failsafe: restored %s Mode", flightmode->name());
    }
}

// cancel a pending restore to mode, for a pilot switching that mode off with an auxiliary switch
void Copter::failsafe_ekf_restore_cancel(Mode::Number mode)
{
    if (ekf_check_state.restore_mode == mode) {
        ekf_check_state.restore_pending = false;
    }
}

// re-check if the flight mode requires GPS but EKF failsafe is active
// this should be called by flight modes that are changing their submode from one that does NOT require a position estimate to one that does
void Copter::failsafe_ekf_recheck()
{
    // return immediately if not in ekf failsafe
    if (!failsafe.ekf) {
        return;
    }

    // trigger EKF failsafe action
    failsafe_ekf_event();
}

// check for ekf yaw reset and adjust target heading, also log position reset
void Copter::check_ekf_reset()
{
    // check for yaw reset
    const uint16_t new_yaw_reset_count = ahrs.get_yaw_reset_count();
    if (new_yaw_reset_count != ahrs_yaw_reset_count) {
        attitude_control->inertial_frame_reset();
        ahrs_yaw_reset_count = new_yaw_reset_count;
    }

    // check for change in primary EKF, reset attitude target and log.  AC_PosControl handles position target adjustment
    const auto new_reset_count = ahrs.get_last_attitude_reset_count();
    if (new_reset_count != attitude_reset_count) {
        attitude_control->inertial_frame_reset();
        attitude_reset_count = new_reset_count;
    }
}

// check for high vibrations affecting altitude control
void Copter::check_vibration()
{
    uint32_t now = AP_HAL::millis();

    // assume checks will succeed
    bool innovation_checks_valid = true;

    // check if vertical velocity and position innovations are positive (NKF3.IVD & NKF3.IPD are both positive)
    Vector3f vel_innovation;
    Vector3f pos_innovation;
    Vector3f mag_innovation;
    float tas_innovation;
    float yaw_innovation;
    if (!ahrs.get_innovations(vel_innovation, pos_innovation, mag_innovation, tas_innovation, yaw_innovation)) {
        innovation_checks_valid = false;
    }
    const bool innov_velD_posD_positive = is_positive(vel_innovation.z) && is_positive(pos_innovation.z);

    // check if vertical velocity variance is at least 1 (NK4.SV >= 1.0)
    // filtered variances are updated in ekf_check() which runs at the same rate (10Hz) as this check
    if (!variances_valid) {
        innovation_checks_valid = false;
    }
    const bool is_vibration_affected = ahrs.is_vibration_affected();
    const bool bad_vibe_detected = (innovation_checks_valid && innov_velD_posD_positive && (vel_variance_filt.get() > 1.0f)) || is_vibration_affected;
    const bool do_bad_vibe_actions = (g2.fs_vibe_enabled == 1) && bad_vibe_detected && motors->armed() && !flightmode->has_manual_throttle();

    if (!vibration_check.high_vibes) {
        // initialise timers
        if (!do_bad_vibe_actions) {
            vibration_check.start_ms = now;
        }
        // check if failure has persisted for at least 1 second
        if (now - vibration_check.start_ms > 1000) {
            // switch position controller to use resistant gains
            vibration_check.clear_ms = 0;
            vibration_check.high_vibes = true;
            pos_control->set_vibe_comp(true);
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_OCCURRED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation ON");
        }
    } else {
        // initialise timer
        if (do_bad_vibe_actions) {
            vibration_check.clear_ms = now;
        }
        // turn off vibration compensation after 15 seconds
        if (now - vibration_check.clear_ms > 15000) {
            // restore position controller gains, reset timers and update user
            vibration_check.start_ms = 0;
            vibration_check.high_vibes = false;
            pos_control->set_vibe_comp(false);
            vibration_check.clear_ms = 0;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_RESOLVED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation OFF");
        }
    }

    return;
}
