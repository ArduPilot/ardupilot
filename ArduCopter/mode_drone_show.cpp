#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include <AP_Filesystem/AP_Filesystem.h>
#include <skybrush/skybrush.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
static constexpr char show_path[] = "./collmot/show.skyb";
#else
static constexpr char show_path[] = "/COLLMOT/show.skyb";
#endif

static constexpr float takeoff_height_m = 2.5f;

const AP_Param::GroupInfo ModeDroneShow::var_info[] = {
    // @Param: ORIGIN_LAT
    // @DisplayName: Show origin latitude
    // @Description: Latitude of the common choreography origin in degrees multiplied by 10^7.
    // @Range: -900000000 900000000
    // @User: Standard
    AP_GROUPINFO("ORIGIN_LAT", 2, ModeDroneShow, origin_lat, 0),

    // @Param: ORIGIN_LNG
    // @DisplayName: Show origin longitude
    // @Description: Longitude of the common choreography origin in degrees multiplied by 10^7.
    // @Range: -1800000000 1800000000
    // @User: Standard
    AP_GROUPINFO("ORIGIN_LNG", 3, ModeDroneShow, origin_lng, 0),

    // @Param: ORIENTATION
    // @DisplayName: Show X axis bearing
    // @Description: Clockwise bearing from north to the positive show X axis. Set explicitly before takeoff.
    // @Units: deg
    // @Range: -1 360
    // @User: Standard
    AP_GROUPINFO("ORIENTATION", 4, ModeDroneShow, orientation, -1),
    // @Param: START_TIME
    // @DisplayName: Show start GPS seconds of week
    // @Description: Scheduled start of the choreography in GPS seconds of week. Use -1 for manual start by takeoff command.
    // @Range: -1 604799
    // @Units: s
    // @User: Standard
    AP_GROUPINFO("START_TIME", 1, ModeDroneShow, start_time, -1),

    // @Param: START_MSEC
    // @DisplayName: Show start fractional second
    // @Description: Milliseconds to add to the scheduled GPS start second.
    // @Range: 0 999
    // @Units: ms
    // @User: Standard
    AP_GROUPINFO("START_MSEC", 40, ModeDroneShow, start_msec, 0),

    // @Param: START_AUTH
    // @DisplayName: Scheduled show authorization
    // @Description: Grant after selecting SHOW to allow a scheduled start on an armed vehicle. Revoke during a scheduled flight to land.
    // @Values: 0:Revoked,1:Granted
    // @User: Standard
    AP_GROUPINFO("START_AUTH", 5, ModeDroneShow, start_auth, 0),
    AP_GROUPEND
};

struct ModeDroneShow::Playback {
    FileData *file;
    sb_screenplay_t screenplay;
    sb_show_controller_t controller;
    sb_trajectory_stats_t stats;
    Location origin;
    float angle_rad;
    uint32_t started_ms;
    uint32_t last_update_ms;
    bool running;
    bool scheduled;
    bool sending_lights;
};

ModeDroneShow::ModeDroneShow()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeDroneShow::init(bool ignore_checks)
{
    if (motors->armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: select while disarmed");
        return false;
    }
    start_auth.set(0);
    playback = NEW_NOTHROW Playback{};
    if (!playback) {
        return false;
    }
    if (sb_screenplay_init(&playback->screenplay) != SB_SUCCESS) {
        delete playback;
        playback = nullptr;
        return false;
    }
    sb_trajectory_stats_init(&playback->stats);
    sb_show_controller_init(&playback->controller, &playback->screenplay);
    playback->file = AP::FS().load_file(show_path);
    if (!playback->file ||
        sb_screenplay_update_from_binary_file_in_memory(&playback->screenplay,
            const_cast<uint8_t *>(playback->file->data), playback->file->length) != SB_SUCCESS ||
        sb_screenplay_size(&playback->screenplay) != 1) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: missing or invalid show.skyb");
        exit();
        return false;
    }
    auto *scene = sb_screenplay_get_scene_ptr(&playback->screenplay, 0);
    auto *trajectory = sb_screenplay_scene_get_trajectory(scene);
    sb_trajectory_stats_calculator_t calc;
    sb_trajectory_stats_calculator_init(&calc, 1000.0f);
    calc.takeoff_speed = wp_nav->get_default_speed_up_ms() * 1000.0f;
    calc.acceleration = wp_nav->get_accel_D_mss() * 1000.0f;
    calc.min_ascent = takeoff_height_m * 1000.0f;
    const bool valid = trajectory &&
        sb_trajectory_stats_calculator_run(&calc, trajectory, &playback->stats) == SB_SUCCESS &&
        isfinite(playback->stats.takeoff_time_sec) && isfinite(playback->stats.landing_time_sec) &&
        playback->stats.landing_time_sec > MAX(0.0f, playback->stats.takeoff_time_sec);
    sb_trajectory_stats_calculator_destroy(&calc);
    if (!valid || !ModeGuided::init(ignore_checks)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: invalid takeoff or landing");
        exit();
        return false;
    }
    float spool_time_s = 0;
    if (AP_Param::get("MOT_SPOOL_TIME", spool_time_s) && is_positive(spool_time_s)) {
        playback->stats.takeoff_time_sec = MAX(0.0f, playback->stats.takeoff_time_sec - spool_time_s);
    }
    sb_screenplay_scene_set_duration_msec(scene, playback->stats.duration_msec);
    sb_show_controller_notify_screenplay_changed(&playback->controller);
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SHOW: loaded %.1f seconds", (double)playback->stats.duration_sec);
    return true;
}

bool ModeDroneShow::do_user_takeoff_start_m(float takeoff_alt_m)
{
    if (start_time != -1 && (!playback || !playback->scheduled)) {
        return false;
    }
    Location here;
    if (!playback || playback->running || !ahrs.get_location(here) ||
        (origin_lat == 0 && origin_lng == 0) || !isfinite(orientation.get()) ||
        orientation < 0 || orientation > 360) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: check origin and orientation");
        return false;
    }
    auto &p = *playback;
    p.angle_rad = radians(orientation.get());
    const auto &start = p.stats.initial_pos;
    float ground_home_m;
    if (!here.get_alt_m(Location::AltFrame::ABOVE_HOME, ground_home_m)) {
        return false;
    }
    p.origin = Location(origin_lat, origin_lng, 0, Location::AltFrame::ABOVE_HOME);
    if (!p.origin.check_latlng()) {
        return false;
    }
    p.origin.set_alt_m(ground_home_m - start.z * 0.001f, Location::AltFrame::ABOVE_HOME);
    Location pad = p.origin;
    const float c = cosf(p.angle_rad);
    const float s = sinf(p.angle_rad);
    pad.offset((c * start.x + s * start.y) * 0.001f, (s * start.x - c * start.y) * 0.001f);
    if (pad.get_distance(here) > 3.0f) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: outside assigned takeoff position");
        return false;
    }
    // The stats calculator uses a 2.5 m ascent before trajectory handover.
    if (!ModeGuided::do_user_takeoff_start_m(ground_home_m + takeoff_height_m)) {
        return false;
    }
    p.started_ms = AP_HAL::millis() - uint32_t(MAX(0.0f, p.stats.takeoff_time_sec) * 1000.0f);
    p.running = true;
    return true;
}

bool ModeDroneShow::update_target(uint32_t elapsed_ms)
{
    auto &p = *playback;
    if (sb_show_controller_update_time_msec(&p.controller, elapsed_ms) != SB_SUCCESS) {
        return false;
    }
    const auto *out = sb_show_controller_get_current_output(&p.controller);
    sb_vector3_t pos, vel{};
    if (!out || !sb_control_output_get_position_if_set(out, &pos)) {
        return false;
    }
    sb_control_output_get_velocity_if_set(out, &vel);
    sb_rgb_color_t color;
    if (sb_control_output_get_color_if_set(out, &color)) {
        p.sending_lights = true;
        AP_Notify::handle_rgb(color.red, color.green, color.blue);
    }
    if (!isfinite(pos.x) || !isfinite(pos.y) || !isfinite(pos.z) ||
        !isfinite(vel.x) || !isfinite(vel.y) || !isfinite(vel.z)) {
        return false;
    }
    const float c = cosf(p.angle_rad);
    const float s = sinf(p.angle_rad);
    Location target = p.origin;
    target.offset((c * pos.x + s * pos.y) * 0.001f, (s * pos.x - c * pos.y) * 0.001f);
    target.alt += int32_t(pos.z * 0.1f);
    Vector3p ned, current;
    if (!target.get_vector_from_origin_NED_m(ned) || !ahrs.get_relative_position_NED_origin(current)) {
        return false;
    }
    if (submode() == SubMode::TakeOff) {
        // Skybrush hands over during the climb, once the vehicle reaches 70%
        // of its takeoff height and the choreography has caught up with it.
        const float target_height_m = (pos.z - p.stats.initial_pos.z) * 0.001f;
        const float actual_height_m = target_height_m + ned.z - current.z;
        if (actual_height_m < takeoff_height_m * 0.7f || target_height_m < actual_height_m) {
            return true;
        }
    }
    if ((ned - current).xy().length() > 3.0f || fabsf(ned.z - current.z) > 3.0f) {
        return false;
    }
    const Vector3f velocity((c * vel.x + s * vel.y) * 0.001f,
                            (s * vel.x - c * vel.y) * 0.001f, -vel.z * 0.001f);
    float yaw_deg = 0;
    const bool use_yaw = sb_control_output_get_yaw_if_set(out, &yaw_deg);
    return (!use_yaw || isfinite(yaw_deg)) &&
        set_pos_vel_NED_m(ned, velocity, use_yaw, p.angle_rad + radians(yaw_deg));
}

void ModeDroneShow::check_scheduled_start()
{
    if (start_auth != 1 || start_time < 0 || start_time > 604799 ||
        start_msec < 0 || start_msec > 999) {
        return;
    }
    const auto &gps = AP::gps();
    const uint32_t now = AP_HAL::millis();
    const uint32_t age = now - gps.last_fix_time_ms();
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D || !gps.time_week() || age > 500) {
        return;
    }
    constexpr int32_t week_ms = 604800000;
    int32_t elapsed = int32_t(gps.time_week_ms() + age) - (start_time * 1000 + start_msec);
    if (elapsed < -week_ms / 2) {
        elapsed += week_ms;
    } else if (elapsed > week_ms / 2) {
        elapsed -= week_ms;
    }
    const int32_t due = int32_t(MAX(0.0f, playback->stats.takeoff_time_sec) * 1000.0f);
    if (elapsed < due) {
        return;
    }
    playback->scheduled = true;
    if (elapsed - due > 500 || !do_user_takeoff_U_m(takeoff_height_m, true)) {
        start_auth.set(0);
        playback->scheduled = false;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: scheduled start missed");
        return;
    }
    playback->started_ms = now - uint32_t(elapsed);
}

void ModeDroneShow::start_landing(ModeReason reason)
{
    // LAND inherits an active vertical controller. Run it in this same fast
    // loop so that its first update follows the final SHOW update by one tick.
    if (set_mode(Number::LAND, reason)) {
        copter.mode_land.run();
    } else {
        hold_position();
        ModeGuided::run();
    }
}

void ModeDroneShow::run()
{
    auto &p = *playback;
    const uint32_t now = AP_HAL::millis();
    if (!p.running) {
        check_scheduled_start();
    }
    if (p.running && (!motors->armed() || (p.scheduled && start_auth != 1))) {
        start_landing(ModeReason::FAILSAFE);
        return;
    }
    if (p.running && now - p.last_update_ms >= 100) {
        p.last_update_ms = now;
        const uint32_t elapsed = now - p.started_ms;
        if (elapsed * 0.001f >= p.stats.landing_time_sec) {
            start_landing(ModeReason::MISSION_END);
            return;
        }
        if (!update_target(elapsed)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: invalid target or tracking error");
            start_landing(ModeReason::FAILSAFE);
            return;
        }
    }
    ModeGuided::run();
}

void ModeDroneShow::exit()
{
    if (playback) {
        if (playback->sending_lights) {
            AP_Notify::handle_rgb(0, 0, 0);
        }
        sb_trajectory_stats_destroy(&playback->stats);
        sb_show_controller_destroy(&playback->controller);
        sb_screenplay_destroy(&playback->screenplay);
        delete playback->file;
        delete playback;
        playback = nullptr;
    }
}
#endif
