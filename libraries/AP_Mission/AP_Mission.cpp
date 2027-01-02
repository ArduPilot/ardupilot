/// @file    AP_Mission.cpp
/// @brief   Handles the MAVLINK command mission stack.  Reads and writes mission to storage.

#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED

#include <AP_AHRS/AP_AHRS.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Camera/AP_Camera.h>
#include <AP_Gripper/AP_Gripper_config.h>
#include "AP_Mission.h"
#include <AP_Scripting/AP_Scripting.h>
#include <AP_ServoRelayEvents/AP_ServoRelayEvents_config.h>
#include <AP_Terrain/AP_Terrain.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel_config.h>
#include <AC_Fence/AC_Fence.h>
#include <AP_Logger/AP_Logger.h>

// MAV_CMD_CONDITION_GATE is the only command with a 16-bit id and a location.
// A build which does not execute it does not know the format of a mission
// which holds one, so that it is not flown without it.
#define AP_MISSION_WIDE_CMD_ENABLED (AP_MISSION_CONDITION_GATE_ENABLED && APM_BUILD_TYPE(APM_BUILD_ArduPlane))

const AP_Param::GroupInfo AP_Mission::var_info[] = {

    // @Param: TOTAL
    // @DisplayName: Total mission commands
    // @Description: The number of mission mission items that has been loaded by the ground station. Do not change this manually.
    // @Range: 0 32766
    // @Increment: 1
    // @User: Advanced
    // @ReadOnly: True
    AP_GROUPINFO_FLAGS("TOTAL",  0, AP_Mission, _cmd_total, 0, AP_PARAM_FLAG_INTERNAL_USE_ONLY),

    // @Param: RESTART
    // @DisplayName: Mission Restart when entering Auto mode
    // @Description: Controls mission starting point when entering Auto mode (either restart from beginning of mission or resume from last command run)
    // @Values: 0:Resume Mission, 1:Restart Mission
    // @User: Advanced
    AP_GROUPINFO("RESTART",  1, AP_Mission, _restart, AP_MISSION_RESTART_DEFAULT),

    // @Param: OPTIONS
    // @DisplayName: Mission options bitmask
    // @Description: Bitmask of what options to use in missions. If the DontZeroCounter counter option is set than on completion of a jump loop the counter is left at zero, so the jump will not happen again if the loop is re-entered.
    // @Bitmask: 0:Clear Mission on reboot, 1:Use distance to land calc on battery failsafe,2:ContinueAfterLand, 3:DontZeroCounter
    // @Bitmask{Copter}: 0:Clear Mission on reboot, 2:ContinueAfterLand
    // @Bitmask{Rover, Sub}: 0:Clear Mission on reboot
    // @User: Advanced
    AP_GROUPINFO("OPTIONS",  2, AP_Mission, _options, AP_MISSION_OPTIONS_DEFAULT),

    AP_GROUPEND
};

extern const AP_HAL::HAL& hal;

#if AP_MISSION_EXTENSIONS_ENABLED
bool AP_Mission_Storage::Extension::valid(uint16_t command) const
{
    // The rule that applies to each command. Any other command with a
    // location takes a whole number of at least one in param1.
    enum Rule : uint8_t { LAND_TAKEOFF, FINITE3, NAN1, ANY_FINITE3, ANY_NAN3, ANY_ZERO3, U16_ZERO3, U8_ZERO3,
                          CENTI_ZERO3, OFFSET_ZERO3, SCRIPT_TIME, ATTITUDE_TIME, GIMBAL, WAYPOINT, TURNS, TIME, OTHER };
    static const uint16_t commands[] {
        MAV_CMD_NAV_LAND, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_NAV_LOITER_TO_ALT,
        MAV_CMD_DO_SET_ROI_LOCATION, MAV_CMD_DO_SET_ROI_NONE, MAV_CMD_SET_CAMERA_ZOOM, MAV_CMD_SET_CAMERA_FOCUS,
        MAV_CMD_VIDEO_START_CAPTURE, MAV_CMD_VIDEO_STOP_CAPTURE,
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        MAV_CMD_DO_MOUNT_CONTROL,
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        MAV_CMD_NAV_VTOL_TAKEOFF, MAV_CMD_NAV_VTOL_LAND,
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        MAV_CMD_DO_SET_ROI,
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        MAV_CMD_DO_SET_CAM_TRIGG_DIST,
        MAV_CMD_DO_GO_AROUND, MAV_CMD_DO_DIGICAM_CONTROL, MAV_CMD_DO_FENCE_ENABLE, MAV_CMD_DO_AUTOTUNE_ENABLE,
        MAV_CMD_DO_VTOL_TRANSITION,
        MAV_CMD_DO_GUIDED_LIMITS, MAV_CMD_DO_SET_RESUME_REPEAT_DIST, MAV_CMD_NAV_SPLINE_WAYPOINT, MAV_CMD_NAV_ARC_WAYPOINT,
        MAV_CMD_NAV_ALTITUDE_WAIT, MAV_CMD_DO_ENGINE_CONTROL, MAV_CMD_NAV_PAYLOAD_PLACE, MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET,
        MAV_CMD_NAV_SCRIPT_TIME, MAV_CMD_NAV_ATTITUDE_TIME, MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
        MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_TIME,
    };
    static const uint8_t rules[] {
        LAND_TAKEOFF, LAND_TAKEOFF, FINITE3, FINITE3,
        NAN1, NAN1, NAN1, NAN1,
        NAN1, NAN1,
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        ANY_FINITE3,
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        ANY_FINITE3, ANY_FINITE3,
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        ANY_FINITE3,
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        ANY_NAN3,
        ANY_ZERO3, ANY_ZERO3, ANY_ZERO3, ANY_ZERO3,
        ANY_ZERO3,
        U16_ZERO3, U16_ZERO3, U16_ZERO3, U16_ZERO3,
        U8_ZERO3, CENTI_ZERO3, CENTI_ZERO3, OFFSET_ZERO3,
        SCRIPT_TIME, ATTITUDE_TIME, GIMBAL,
        WAYPOINT, TURNS, TIME,
    };
    static_assert(ARRAY_SIZE(commands) == ARRAY_SIZE(rules), "one rule per command");
    uint8_t rule = OTHER;
    for (uint8_t i = 0; i < ARRAY_SIZE(commands); i++) {
        if (commands[i] == command) {
            rule = rules[i];
            break;
        }
    }
    // param1 must be finite and within [lo, hi], then param3 is checked
    float lo = 0;
    float hi = UINT16_MAX;
    switch (rule) {
    case LAND_TAKEOFF:
        if (!is_zero(param3) && !(is_equal(param3, 1.0f) && isfinite(param2) && isfinite(param4))) {
            return false;
        }
        break;
    case NAN1:
        return isnan(param1) && is_zero(param3);
    case ANY_FINITE3:
    case ANY_NAN3:
    case ANY_ZERO3:
        lo = -FLT_MAX;
        hi = FLT_MAX;
        break;
    case U8_ZERO3:
        hi = UINT8_MAX;
        break;
    case CENTI_ZERO3:
        hi = 655.35f;
        break;
    case OFFSET_ZERO3:
        lo = -327.68f;
        hi = 327.67f;
        break;
    case SCRIPT_TIME:
        return isfinite(param1) && param1 >= 0 && param1 <= 255 && param1 <= floorf(param1) &&
               isfinite(param2) && param2 >= 0 && param2 <= 255 && isfinite(param3) && isfinite(param4);
    case ATTITUDE_TIME:
        return isfinite(param1) && param1 >= 0 && param1 <= UINT16_MAX &&
               isfinite(param2) && fabsf(param2) <= 180 && isfinite(param3) && fabsf(param3) <= 90 &&
               isfinite(param4) && param4 >= -180 && param4 <= 360;
    case GIMBAL:
        // Mode-only requests can omit both pairs. The mode flags
        // live in the base record and are checked at upload.
        return !isinf(param1) && !isinf(param2) && !isinf(param3) && !isinf(param4);
    case WAYPOINT:
        if (!isfinite(param2) || param2 < 0 || param2 > UINT16_MAX || isinf(param4)) {
            return false;
        }
        break;
    case TURNS:
        hi = 255;
        break;
    case OTHER:
        if (command < 256 || !AP_Mission::cmd_has_location(command)) {
            return false;
        }
        lo = 1;
        break;
    }
    if (!isfinite(param1) || param1 < lo || param1 > hi || (rule == OTHER && param1 > floorf(param1))) {
        return false;
    }
    switch (rule) {
    case LAND_TAKEOFF:
    case FINITE3:
    case ANY_FINITE3:
        return isfinite(param3);
    case ANY_NAN3:
        return isnan(param3) || is_zero(param3);
    case WAYPOINT:
    case TURNS:
    case TIME:
        return isfinite(param3) && fabsf(param3) <= UINT16_MAX;
    default:
        return is_zero(param3);
    }
}
#endif

// storage object
AP_Mission_Storage AP_Mission::_storage;

HAL_Semaphore AP_Mission::_rsem;

///
/// public mission methods
///

/// init - initialises this library including checks the version in eeprom matches this library
void AP_Mission::init()
{
    _unknown_format = false;
    bool available = true;
#if AP_SDCARD_STORAGE_ENABLED
    const uint16_t size_kb = AP_BoardConfig::get_sdcard_mission_kb();
    if (size_kb > 0) {
        available = _storage.attach_file(AP_MISSION_SDCARD_FILENAME, size_kb);
    }
#endif
    _commands_max = available && check_eeprom_version() ? _storage.capacity() : 0;
    if (_commands_max != 0) {
        update_wide_marker();
    }
#if AP_MISSION_INDEX_ENABLED
    _index.reset();
#endif // AP_MISSION_INDEX_ENABLED
#if AP_SDCARD_STORAGE_ENABLED
    _failed_sdcard_storage = size_kb > 0 && _commands_max == 0;
#endif
    if (_commands_max == 0 || _cmd_total.get() < 0 || _cmd_total.get() > _commands_max) {
        // Leave the saved count intact so restoring the file or firmware works.
        _cmd_total.set(0);
    }
    if (_commands_max == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, _unknown_format ? "Mission format unknown: clear it" : "Mission storage unavailable");
    }

#if AP_MISSION_EXTENSIONS_ENABLED
    if (_commands_max > 0) {
        _storage.load_extensions(_cmd_total.get());
    }
#endif

    // initialize the jump tracking array
    init_jump_tracking();

    // If Mission Clear bit is set then it should clear the mission, otherwise retain the mission.
    if (option_is_set(Option::CLEAR_ON_BOOT)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Clearing Mission");
        clear();
    }

    _last_change_time_ms = AP_HAL::millis();
}

/// start - resets current commands to point to the beginning of the mission
///     To-Do: should we validate the mission first and return true/false?
void AP_Mission::start()
{
    _flags.state = MISSION_RUNNING;

    reset(); // reset mission to the first command, resets jump tracking

    // advance to the first command
    if (!advance_current_nav_cmd()) {
        // on failure set mission complete
        complete();
    }
}

/// stop - stops mission execution.  subsequent calls to update() will have no effect until the mission is started or resumed
void AP_Mission::stop()
{
    _flags.state = MISSION_STOPPED;

    // the vehicle can move away from the rejoin point while the mission is stopped,
    // so resume at the end of the leg instead
    if (_flags.rejoining_return_path) {
        _flags.rejoining_return_path = false;
        if (!read_cmd_from_storage(_rejoin.leg_end_index, _nav_cmd)) {
            // the leg end has been removed so the mission restarts when resumed
            _nav_cmd.index = AP_MISSION_CMD_INDEX_NONE;
        }
    }
}

/// resume - continues the mission execution from where we last left off
///     previous running commands will be re-initialized
void AP_Mission::resume()
{
    // the resumed command starts from wherever the vehicle is, not from the previous nav command
    _flags.nav_cmd_follows_prev = false;

    // if mission had completed then start it from the first command
    if (_flags.state == MISSION_COMPLETE) {
        start();
        return;
    }

    // if mission had stopped then restart it
    if (_flags.state == MISSION_STOPPED) {
        _flags.state = MISSION_RUNNING;

        // if no valid nav command index restart from beginning
        if (_nav_cmd.index == AP_MISSION_CMD_INDEX_NONE) {
            start();
            return;
        }
    }

    // ensure cache coherence
    if (!read_cmd_from_storage(_nav_cmd.index, _nav_cmd)) {
        // if we failed to read the command from storage, then the command may have
        // been from a previously loaded mission it is illogical to ever resume
        // flying to a command that has been excluded from the current mission
        start();
        return;
    }

    // a return path rejoin point is part way along a leg so it is not in storage,
    // if the mission has changed since it was calculated continue to the end of the leg
    if (_flags.rejoining_return_path) {
        if ((_last_change_time_ms == _rejoin.change_time_ms) && start_command(_rejoin.cmd)) {
            _nav_cmd = _rejoin.cmd;
            _flags.nav_cmd_loaded = true;
            return;
        }
        // the leg end may have been removed by the mission change
        Mission_Command leg_end_cmd;
        if (!read_cmd_from_storage(_rejoin.leg_end_index, leg_end_cmd)) {
            start();
            return;
        }
        set_current_cmd(_rejoin.leg_end_index);
        return;
    }

    // rewind the mission wp if the repeat distance has been set via MAV_CMD_DO_SET_RESUME_REPEAT_DIST
    if (_repeat_dist > 0 && _wp_index_history[LAST_WP_PASSED] != AP_MISSION_CMD_INDEX_NONE) {
        // if not already in a resume state calculate the position to rewind to
        Mission_Command tmp_cmd;
        if (!_flags.resuming_mission && calc_rewind_pos(tmp_cmd)) {
            _resume_cmd = tmp_cmd;
        }

        // resume mission to rewound position
        if (_resume_cmd.index != AP_MISSION_CMD_INDEX_NONE && start_command(_resume_cmd)) {
            _nav_cmd = _resume_cmd;
            _flags.nav_cmd_loaded = true;
            // set flag to prevent history being re-written
            _flags.resuming_mission = true;
            return;
        }
    }

    // restart active navigation command. We run these on resume()
    // regardless of whether the mission was stopped, as we may be
    // re-entering AUTO mode and the nav_cmd callback needs to be run
    // to setup the current target waypoint

    if (_flags.do_cmd_loaded && _do_cmd.index != AP_MISSION_CMD_INDEX_NONE) {
        // restart the active do command, which will also load the nav command for us
        set_current_cmd(_do_cmd.index);
    } else if (_flags.nav_cmd_loaded) {
        // restart the active nav command
        set_current_cmd(_nav_cmd.index);
    }

    // Note: if there is no active command then the mission must have been stopped just after the previous nav command completed
    //      update will take care of finding and starting the nav command
}

/// check if the next nav command is a takeoff, skipping delays
bool AP_Mission::is_takeoff_next(uint16_t cmd_index)
{
    Mission_Command cmd = {};

    // look ahead on one private copy of the jump tracking for the whole scan, so a finite jump
    // taken while finding one nav command is not taken again while finding the next
    jump_tracking_array_t jump_state;
    memcpy(jump_state, _jump_tracking, sizeof(jump_state));

    // check a maximum of 16 items, remembering that missions can have
    // loops in them
    for (uint8_t i=0; i<16; i++) {
        if (!get_next_nav_cmd(cmd_index, cmd, jump_state)) {
            return false;
        }
        // resume the search after the command found, which a jump may have moved
        cmd_index = cmd.index + 1;
        switch (cmd.id) {
        // any of these are considered a takeoff command:
        case MAV_CMD_NAV_VTOL_TAKEOFF:
        case MAV_CMD_NAV_TAKEOFF:
            return true;
        // any of these are considered "skippable" when determining if
        // we "start with a takeoff command"
        case MAV_CMD_DO_AUX_FUNCTION:
        case MAV_CMD_NAV_DELAY:
            continue;
        default:
            return false;
        }
    }
    return false;
}

/// check mission starts with a takeoff command
bool AP_Mission::starts_with_takeoff_cmd()
{
    uint16_t cmd_index = _restart ? AP_MISSION_CMD_INDEX_NONE : _nav_cmd.index;
    if (cmd_index == AP_MISSION_CMD_INDEX_NONE) {
        cmd_index = AP_MISSION_FIRST_REAL_COMMAND;
    }
    return is_takeoff_next(cmd_index);
}

/*
    return true if MIS_OPTIONS is set to allow continue of mission
    logic after a land and the next waypoint is a takeoff. If this
    is false then after a landing is complete the vehicle should 
    disarm and mission logic should stop
*/
bool AP_Mission::continue_after_land_check_for_takeoff()
{
    if (!continue_after_land()) {
        return false;
    }
    if (_nav_cmd.index == AP_MISSION_CMD_INDEX_NONE) {
        return false;
    }
    return is_takeoff_next(_nav_cmd.index+1);
}

/// start_or_resume - if MIS_AUTORESTART=0 this will call resume(), otherwise it will call start()
void AP_Mission::start_or_resume()
{
    if (_restart == 1 && !_force_resume) {
        start();
    } else {
        resume();
        _force_resume = false;
    }
}

/// reset - reset mission to the first command
void AP_Mission::reset()
{
    _flags.nav_cmd_loaded  = false;
    _flags.nav_cmd_follows_prev = false;
    _flags.do_cmd_loaded   = false;
    _flags.do_cmd_all_done = false;
    _flags.in_landing_sequence = false;
    _flags.in_return_path = false;
    _flags.rejoining_return_path = false;
    _nav_cmd.index         = AP_MISSION_CMD_INDEX_NONE;
    _do_cmd.index          = AP_MISSION_CMD_INDEX_NONE;
    _prev_nav_cmd_index    = AP_MISSION_CMD_INDEX_NONE;
    _prev_nav_cmd_wp_index = AP_MISSION_CMD_INDEX_NONE;
    _prev_nav_cmd_id       = AP_MISSION_CMD_ID_NONE;
    init_jump_tracking();
    reset_wp_history();
}

/// clear - clears out mission
///     returns false if mission was running so it could not be cleared
bool AP_Mission::clear()
{
    // do not allow clearing the mission while it is running unless disarmed
    if (hal.util->get_soft_armed() && _flags.state == MISSION_RUNNING) {
        return false;
    }

    if (_unknown_format && !reinitialise_storage()) {
        return false;
    }

    // remove all commands
    truncate(0);

    // clear index to commands
    _nav_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    _do_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    _flags.nav_cmd_loaded = false;
    _flags.do_cmd_loaded = false;
    _flags.state = MISSION_STOPPED;
    // return success
    return true;
}


/// trucate - truncate any mission items beyond index
void AP_Mission::truncate(uint16_t index)
{
    WITH_SEMAPHORE(_rsem);
    reset_inexact_report();
    // the start of an upload replaces a format this firmware does not know
    if (_unknown_format && !reinitialise_storage()) {
        return;
    }
    if ((unsigned)_cmd_total > index) {
#if AP_MISSION_EXTENSIONS_ENABLED
        _storage.truncate(index);
#endif
        _cmd_total.set_and_save(index);
#if AP_MISSION_INDEX_ENABLED
        if (index <= _index.next()) {
            _index.reset();
        }
#endif // AP_MISSION_INDEX_ENABLED
        _last_change_time_ms = AP_HAL::millis();
    }
}

void AP_Mission::update_wide_marker()
{
#if AP_MISSION_EXTENSIONS_ENABLED
    if (!_storage.wide_marked()) {
        return;
    }
    const uint16_t count = num_commands();
    for (uint16_t i = 1; i < count; i++) {
        const uint16_t id = get_command_id(i);
        if (id >= 256 && stored_in_location(id)) {
            return;
        }
    }
    _storage.unmark_wide();
#endif // AP_MISSION_EXTENSIONS_ENABLED
}

/// update - ensures the command queues are loaded with the next command and calls main programs command_init and command_verify functions to progress the mission
///     should be called at 10hz or higher
void AP_Mission::update()
{
    // exit immediately if not running or no mission commands
    if (_flags.state != MISSION_RUNNING || _cmd_total == 0) {
        return;
    }

    update_exit_position();

    // mission_change events
    if (_last_change_time_prev_ms != _last_change_time_ms) {
        _last_change_time_prev_ms = _last_change_time_ms;
        on_mission_timestamp_change();
    }

    // save persistent waypoint_num for watchdog restore
    hal.util->persistent_data.waypoint_num = _nav_cmd.index;

    // check if we have an active nav command
    if (!_flags.nav_cmd_loaded || _nav_cmd.index == AP_MISSION_CMD_INDEX_NONE) {
        // advance in mission if no active nav command
        if (!advance_current_nav_cmd()) {
            // failure to advance nav command means mission has completed
            complete();
            return;
        }
    } else {
        // run the active nav command
        if (verify_command(_nav_cmd)) {
            // market _nav_cmd as complete (it will be started on the next iteration)
            _flags.nav_cmd_loaded = false;
            // immediately advance to the next mission command
            if (!advance_current_nav_cmd()) {
                // failure to advance nav command means mission has completed
                complete();
                return;
            }
        }
    }

    // check if we have an active do command
    if (!_flags.do_cmd_loaded) {
        advance_current_do_cmd();
    } else {
        // check the active do command
        if (verify_command(_do_cmd)) {
            // mark _do_cmd as complete
            _flags.do_cmd_loaded = false;
        }
    }
}

// handle events for when the mission has been updated (but maybe not changed)
void AP_Mission::on_mission_timestamp_change()
{
    _jump_tag.age = 0;
}

bool AP_Mission::verify_command(const Mission_Command& cmd)
{
    switch (cmd.id) {
    // do-commands always return true for verify:
#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:
#endif
    case MAV_CMD_DO_SET_SERVO:
    case MAV_CMD_DO_SET_RELAY:
    case MAV_CMD_DO_REPEAT_SERVO:
    case MAV_CMD_DO_REPEAT_RELAY:
    case MAV_CMD_DO_DIGICAM_CONFIGURE:
    case MAV_CMD_DO_DIGICAM_CONTROL:
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_PARACHUTE:
    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
    case MAV_CMD_DO_SPRAYER:
    case MAV_CMD_DO_AUX_FUNCTION:
    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
    case MAV_CMD_JUMP_TAG:
    case MAV_CMD_IMAGE_START_CAPTURE:
    case MAV_CMD_IMAGE_STOP_CAPTURE:
    case MAV_CMD_SET_CAMERA_ZOOM:
    case MAV_CMD_SET_CAMERA_FOCUS:
    case MAV_CMD_SET_CAMERA_SOURCE:
    case MAV_CMD_VIDEO_START_CAPTURE:
    case MAV_CMD_VIDEO_STOP_CAPTURE:
        return true;
    default:
        return _cmd_verify_fn(cmd);
    }
}

bool AP_Mission::start_command(const Mission_Command& cmd)
{
#if HAL_LOGGING_ENABLED
    if (log_start_mission_item_bit != (uint32_t)-1) {
        auto &logger = AP::logger();
        if (logger.should_log(log_start_mission_item_bit)) {
            logger.Write_MISE(*this, cmd);
        }
    }
#endif

    // check for landing related commands and set flags
    if (is_landing_type_cmd(cmd.id) || cmd.id == MAV_CMD_DO_LAND_START) {
        _flags.in_landing_sequence = true;

    } else if (cmd.id == MAV_CMD_DO_RETURN_PATH_START) {
        _flags.in_return_path = true;

    } else if (is_takeoff_type_cmd(cmd.id)) {
        // Clear landing and return path flags on takeoff
        _flags.in_landing_sequence = false;
        _flags.in_return_path = false;

    }

    switch (cmd.id) {
    case MAV_CMD_DO_JUMP:
    case MAV_CMD_JUMP_TAG:
    case MAV_CMD_DO_JUMP_TAG:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: %u %s %u", cmd.index, cmd.type(), (unsigned)cmd.p1);
        break;

    default:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: %u %s", cmd.index, cmd.type());
        break;

    }

    switch (cmd.id) {
#if AP_RC_CHANNEL_ENABLED
    case MAV_CMD_DO_AUX_FUNCTION:
        return start_command_do_aux_function(cmd);
#endif
#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:
        return start_command_do_gripper(cmd);
#endif
#if AP_SERVORELAYEVENTS_ENABLED
    case MAV_CMD_DO_SET_SERVO:
    case MAV_CMD_DO_SET_RELAY:
    case MAV_CMD_DO_REPEAT_SERVO:
    case MAV_CMD_DO_REPEAT_RELAY:
        return start_command_do_servorelayevents(cmd);
#endif
#if AP_CAMERA_ENABLED
    case MAV_CMD_DO_DIGICAM_CONFIGURE:
    case MAV_CMD_DO_DIGICAM_CONTROL:
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
    case MAV_CMD_IMAGE_START_CAPTURE:
    case MAV_CMD_IMAGE_STOP_CAPTURE:
    case MAV_CMD_SET_CAMERA_ZOOM:
    case MAV_CMD_SET_CAMERA_FOCUS:
    case MAV_CMD_SET_CAMERA_SOURCE:
    case MAV_CMD_VIDEO_START_CAPTURE:
    case MAV_CMD_VIDEO_STOP_CAPTURE:
        return start_command_camera(cmd);
#endif
#if AP_FENCE_ENABLED
    case MAV_CMD_DO_FENCE_ENABLE:
        return start_command_fence(cmd);
#endif
    case MAV_CMD_DO_PARACHUTE:
        return start_command_parachute(cmd);
    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
        return start_command_do_scripting(cmd);
    case MAV_CMD_DO_SPRAYER:
        return start_command_do_sprayer(cmd);
    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
        return command_do_set_repeat_dist(cmd);
    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
        return start_command_do_gimbal_manager_pitchyaw(cmd);
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
        // Keep the vehicle-specific yaw behaviour for legacy selector zero.
        return cmd.p1 == 0 ? _cmd_start_fn(cmd) : start_command_do_set_roi(cmd);
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
        return start_command_do_set_roi_wpnext_offset(cmd);
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_JUMP_TAG:
        _jump_tag.tag = cmd.content.jump.target;
        _jump_tag.age = 1;
        FALLTHROUGH; // fall through in case the vehicle handles tag events
    default:
        return _cmd_start_fn(cmd);
    }
}

///
/// public command methods
///

/// add_cmd - adds a command to the end of the command list and writes to storage
///     returns true if successfully added, false on failure
///     cmd.index is updated with it's new position in the mission
bool AP_Mission::add_cmd(Mission_Command& cmd)
{
    // Add home if its not already present
    if (_cmd_total < 1) {
        write_home_to_storage();
        if (_cmd_total < 1) {
            return false;
        }
    }

    // attempt to write the command to storage
    bool ret = write_cmd_to_storage(_cmd_total, cmd);

    if (ret) {
        // update command's index
        cmd.index = _cmd_total;
        // increment total number of commands
        _cmd_total.set_and_save(_cmd_total + 1);
    }

    return ret;
}

/// replace_cmd - replaces the command at position 'index' in the command list with the provided cmd
///     replacing the current active command will have no effect until the command is restarted
///     returns true if successfully replaced, false on failure
bool AP_Mission::replace_cmd(uint16_t index, const Mission_Command& cmd, bool replacing_rest)
{
    // sanity check index
    if (index >= (unsigned)_cmd_total) {
        return false;
    }

    // Writing index zero is not allowed, it must be home
    if (index == 0) {
        return _cmd_total > 0;
    }

    // attempt to write the command to storage
    return write_cmd_to_storage(index, cmd, replacing_rest);
}

/// is_nav_cmd - returns true if the command's id is a "navigation" command, false if "do" or "conditional" command
bool AP_Mission::is_nav_cmd(const Mission_Command& cmd)
{
    // NAV commands all have ids below MAV_CMD_NAV_LAST, plus some exceptions
    return (cmd.id <= MAV_CMD_NAV_LAST ||
            cmd.id == MAV_CMD_NAV_SET_YAW_SPEED ||
            cmd.id == MAV_CMD_NAV_SCRIPT_TIME ||
            cmd.id == MAV_CMD_NAV_ATTITUDE_TIME);
}

/// get_next_nav_cmd - gets next "navigation" command found at or after start_index
///     returns true if found, false if not found (i.e. reached end of mission command list)
///     follows do_jump commands on a private copy of the jump tracking, so the live mission's
///     num_times_run counters are left untouched (advance_current_nav_cmd owns those)
bool AP_Mission::get_next_nav_cmd(uint16_t start_index, Mission_Command& cmd)
{
    // advance a private copy of the jump tracking, seeded from the live state, so the look-ahead
    // follows jumps exactly as execution would (and terminates on finite jumps) without mutating
    // the running mission's counters
    jump_tracking_array_t jump_state;
    memcpy(jump_state, _jump_tracking, sizeof(jump_state));

    return get_next_nav_cmd(start_index, cmd, jump_state);
}

/// get_next_nav_cmd - as above, but follows jumps on the supplied jump_state and leaves it advanced,
///     so a caller chaining several look-aheads can keep one copy across the whole scan
bool AP_Mission::get_next_nav_cmd(uint16_t start_index, Mission_Command& cmd, jump_tracking_array_t &jump_state)
{
    // avoid endless loops, as advance_current_nav_cmd does: a DO_JUMP loop containing no nav
    // command (e.g. a forever jump back over only do-commands) would otherwise spin here
    uint8_t max_loops = 255;

    // search until the end of the mission command list
    uint16_t cmd_index = start_index;
    while (cmd_index < (unsigned)_cmd_total && max_loops-- > 0) {
        // get next command, following jumps on the private cursor
        if (!get_next_cmd(cmd_index, cmd, jump_state)) {
            // no more commands so return failure
            return false;
        }
        // if found a "navigation" command then return it
        if (is_nav_cmd(cmd)) {
            return true;
        }
    }

    // reached the end of the command list or the loop guard without finding a nav command
    return false;
}

/// get the ground course of the next navigation leg in centidegrees
/// from 0 36000. Return default_angle if next navigation
/// leg cannot be determined
int32_t AP_Mission::get_next_ground_course_cd(int32_t default_angle)
{
    Mission_Command cmd;
    if (!get_next_nav_cmd(_nav_cmd.index+1, cmd)) {
        return default_angle;
    }
    // special handling for nav commands with no target location
    switch (cmd.id) {
    case MAV_CMD_NAV_GUIDED_ENABLE:
    case MAV_CMD_NAV_DELAY:
        return default_angle;

    case MAV_CMD_NAV_SET_YAW_SPEED:
        return (_nav_cmd.content.set_yaw_speed.angle_deg * 100);

    default:
        break;
    }

    return _nav_cmd.content.location.get_bearing_to(cmd.content.location);
}

// set_current_cmd - jumps to command specified by index
bool AP_Mission::set_current_cmd(uint16_t index)
{
    // Clear flags
    _flags.in_landing_sequence = false;
    _flags.in_return_path = false;

    // read command to check for DO_LAND_START and DO_RETURN_PATH_START
    Mission_Command cmd;
    if (read_cmd_from_storage(index, cmd)) {
        switch (cmd.id) {
        case MAV_CMD_DO_LAND_START:
            _flags.in_landing_sequence = true;
            break;

        case MAV_CMD_DO_RETURN_PATH_START:
            _flags.in_return_path = true;
            break;

        default:
            break;

        }
    }

    // mission command has been set, don't track history.
    reset_wp_history();

    // sanity check index and that we have a mission
    if (index >= (unsigned)_cmd_total || _cmd_total == 1) {
        return false;
    }

    _flags.rejoining_return_path = false;

    // stop the current running do command
    _do_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    _flags.do_cmd_loaded = false;
    _flags.do_cmd_all_done = false;

    // stop current nav cmd
    _flags.nav_cmd_loaded = false;

    // if index is zero then the user wants to completely restart the mission
    if (index == 0 || _flags.state == MISSION_COMPLETE) {
        _prev_nav_cmd_id    = AP_MISSION_CMD_ID_NONE;
        _prev_nav_cmd_index = AP_MISSION_CMD_INDEX_NONE;
        _prev_nav_cmd_wp_index = AP_MISSION_CMD_INDEX_NONE;
        // reset the jump tracking to zero
        init_jump_tracking();
        if (index == 0) {
            index = 1;
        }
    }

    // if the mission is stopped or completed move the nav_cmd index to the specified point and set the state to stopped
    // so that if the user resumes the mission it will begin at the specified index
    if (_flags.state != MISSION_RUNNING) {
        // avoid endless loops: a jump loop that holds no nav command, such as a
        // forever DO_JUMP over do commands, never runs out of repeats and never
        // reaches a nav command, so the search below would never finish
        uint8_t max_loops = 255;

        // search until we find next nav command or reach end of command list
        while (!_flags.nav_cmd_loaded) {
            if (max_loops-- == 0) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: no nav command found, giving up");
                _nav_cmd.index = AP_MISSION_CMD_INDEX_NONE;
                return false;
            }

            // get next command
            if (!get_next_cmd(index, cmd, _jump_tracking)) {
                _nav_cmd.index = AP_MISSION_CMD_INDEX_NONE;
                return false;
            }

            // check if navigation or "do" command
            if (is_nav_cmd(cmd)) {
                // set current navigation command
                _nav_cmd = cmd;
                _flags.nav_cmd_loaded = true;
            } else {
                // set current do command
                if (!_flags.do_cmd_loaded) {
                    _do_cmd = cmd;
                    _flags.do_cmd_loaded = true;
                }
            }
        }

        // if we have not found a do command then set flag to show there are no do-commands to be run before nav command completes
        if (!_flags.do_cmd_loaded) {
            _flags.do_cmd_all_done = true;
        }

        // if we got this far then the mission can safely be "resumed" from the specified index so we set the state to "stopped"
        _flags.state = MISSION_STOPPED;
        return true;
    }

    // the state must be MISSION_RUNNING, allow advance_current_nav_cmd() to manage starting the item
    if (!advance_current_nav_cmd(index)) {
        // on failure set mission complete
        complete();
        return false;
    }

    // if we got this far we must have successfully advanced the nav command
    return true;
}

// restart current navigation command.  Used to handle external changes to mission
// returns true on success, false if mission is not running or current nav command is invalid
// if the command being flown was removed the vehicle leaves any landing sequence or return path,
// as it does when the restart succeeds
bool AP_Mission::restart_current_nav_cmd()
{
    // return immediately if mission is not running
    if (_flags.state != MISSION_RUNNING) {
        return false;
    }

    // the rejoin point may no longer be on the edited leg so continue to the end of the leg
    if (_flags.rejoining_return_path) {
        // the leg end may have been removed by the mission change, the rejoin is kept
        // so stop() restarts the new mission instead of resuming at the old leg start
        if (_rejoin.leg_end_index >= num_commands()) {
            _flags.in_landing_sequence = false;
            _flags.in_return_path = false;
            return false;
        }
        return set_current_cmd(_rejoin.leg_end_index);
    }

    // return immediately if nav command index is invalid
    const uint16_t nav_cmd_index = get_current_nav_index();
    if (nav_cmd_index == 0) {
        return false;
    }
    if (nav_cmd_index >= num_commands()) {
        _flags.in_landing_sequence = false;
        _flags.in_return_path = false;
        return false;
    }

    return set_current_cmd(_nav_cmd.index);
}

// returns false on any issue at all.
bool AP_Mission::set_item(uint16_t index, mavlink_mission_item_int_t& src_packet)
{
    // this is the on-storage format
    AP_Mission::Mission_Command cmd {};

    // can't handle request for anything bigger than the mission size+1...
    if (index > num_commands()) {
        return false;
    }

    // convert from mavlink-ish format to storage format, if we can.
    if (mavlink_int_to_mission_cmd(src_packet, cmd) != MAV_MISSION_ACCEPTED) {
        return false;
    }

    // Writing index zero is not allowed, it must be home
    if (index == 0) {
        // If home is not already loaded add it so cmd_total is incremented to 1 as would be expected when the returning true
        if (_cmd_total < 1) {
            write_home_to_storage();
        }
        return _cmd_total > 0;
    }

    // A request to set the 'next' item after the end is how we add an extra
    //  item to the list, thus allowing us to write entire missions if needed.
    if (index == num_commands()) {
        return add_cmd(cmd);
    }

    // replacing an existing mission item...
    return AP_Mission::replace_cmd(index, cmd);
}

bool AP_Mission::get_item(uint16_t index, mavlink_mission_item_int_t& ret_packet) const
{
    mavlink_mission_item_int_t tmp;

    // can't handle request for anything bigger than the mission size...
    if (index >= num_commands()) {
        return false;
    }

    // retrieve mission from eeprom
    AP_Mission::Mission_Command cmd {};
    if (!read_cmd_from_storage(index, cmd)) {
        return false;
    }
    // convert into mavlink-ish format for lua and friends.
    if (!mission_cmd_to_mavlink_int(cmd, tmp)) {
        return false;
    }

    // set packet's current field to 1 if this is the command being executed
    if (cmd.id == (uint16_t)get_current_nav_cmd().index) {
        tmp.current = 1;
    }

    ret_packet = tmp;

    return true;
}

// A command opts in only for optional fields with a free location bit.
// In particular LOITER_TURNS owns both type-specific bits for scaling.
// The third bit is only available on narrow IDs (wide IDs need it for p1).
static constexpr uint8_t DEFAULT_PARAM4 = 1U << 0;
static constexpr uint8_t DEFAULT_PARAM3 = 1U << 1;
static constexpr uint8_t DEFAULT_PARAM2 = 1U << 2;
#if AP_MISSION_EXTENSIONS_ENABLED
static constexpr uint8_t LAND_ZERO_YAW = 1U << 1;
#endif

static uint8_t location_default_mask(uint16_t id)
{
    switch (id) {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        return DEFAULT_PARAM4;
    case MAV_CMD_NAV_VTOL_LAND:
        return DEFAULT_PARAM3 | DEFAULT_PARAM4;
    case MAV_CMD_NAV_ARC_WAYPOINT:
        return DEFAULT_PARAM2 | DEFAULT_PARAM3 | DEFAULT_PARAM4;
    default:
        return 0;
    }
}

struct PACKED Packed_Location_Option_Flags {
    uint8_t relative_alt : 1;           // 1 if altitude is relative to home
    uint8_t extra        : 1;           // optional param2 for narrow IDs, required p1 for wide IDs
    uint8_t loiter_ccw   : 1;           // 0 if clockwise, 1 if counter clockwise
    uint8_t terrain_alt  : 1;           // this altitude is above terrain
    uint8_t origin_alt   : 1;           // this altitude is above ekf origin
    uint8_t loiter_xtrack : 1;          // 0 to crosstrack from center of waypoint, 1 to crosstrack from tangent exit location
    uint8_t type_specific_bit_0 : 1;    // each mission item type can use this for storing 1 bit of extra data
    uint8_t type_specific_bit_1 : 1;    // each mission item type can use this for storing 1 bit of extra data
};

struct PACKED PackedLocation {
    union {
        Packed_Location_Option_Flags flags;                    ///< options bitmask (1<<0 = relative altitude)
        uint8_t options;                                /// allows writing all flags to eeprom as one byte
    };
    // by making alt 24 bit we can make p1 in a command 16 bit,
    // allowing an accurate angle in centi-degrees. This keeps the
    // storage cost per mission item at 15 bytes, and allows mission
    // altitudes of up to +/- 83km
    int32_t alt:24;                                     ///< param 2 - Altitude in centimeters (meters * 100) see LOCATION_ALT_MAX_M
    int32_t lat;                                        ///< param 3 - Latitude * 10**7
    int32_t lng;                                        ///< param 4 - Longitude * 10**7
};

union PackedContent {
    // location
    PackedLocation location;      // Waypoint location

    // raw bytes, for reading/writing to eeprom. Note that only 10
    // bytes are available if a 16 bit command ID is used
    uint8_t bytes[12];

};

/// load_cmd_from_storage - load command from storage
///     true is return if successful
bool AP_Mission::read_cmd_from_storage(uint16_t index, Mission_Command& cmd) const
{
    ASSERT_STORAGE_SIZE(PackedContent, 12);

    WITH_SEMAPHORE(_rsem);

    // special handling for command #0 which is home
    if (index == 0) {
        cmd = {};
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        cmd.content.location = AP::ahrs().get_home();
        return true;
    }
    if (index >= (unsigned)_cmd_total || index >= _commands_max) {
        return false;
    }

    // ensure all bytes of cmd are zeroed
    cmd = {};

    AP_Mission_Storage::Record record;
    if (!_storage.read(index, record)) {
        return false;
    }
    PackedContent packed_content {};
    cmd.id = record.id();
    const bool wide_location = cmd.id >= 256 && stored_in_location(cmd.id);
    if (wide_location) {
        const AP_Mission_Storage::Extension *extra = nullptr;
#if AP_MISSION_EXTENSIONS_ENABLED
        AP_Mission_Storage::Extension value;
        bool found;
        if (!_storage.read_extension(index, record, value, found)) {
            return false;
        }
        if (found) {
            extra = &value;
        }
#endif
        if (!record.unpack_location16(cmd.p1, packed_content.bytes, extra)) {
            return false;
        }
    } else if (record.extended()) {
        cmd.p1 = record.p1();
        memcpy(packed_content.bytes, record.bytes + 5, 10);
        format_conversion(record.bytes[0], cmd, packed_content);
    } else {
        cmd.p1 = record.p1();
        memcpy(packed_content.bytes, record.bytes + 3, 12);
    }

    if (stored_in_location(cmd.id)) {
        // Location is not PACKED; field-wise copy it:
        cmd.content.location.relative_alt = packed_content.location.flags.relative_alt;
        cmd.content.location.loiter_ccw = packed_content.location.flags.loiter_ccw;
        cmd.content.location.terrain_alt = packed_content.location.flags.terrain_alt;
        cmd.content.location.origin_alt = packed_content.location.flags.origin_alt;
        cmd.content.location.loiter_xtrack = packed_content.location.flags.loiter_xtrack;
        cmd.content.location.alt = packed_content.location.alt;
        cmd.content.location.lat = packed_content.location.lat;
        cmd.content.location.lng = packed_content.location.lng;

#if AP_MISSION_EXTENSIONS_ENABLED
        if (!wide_location && packed_content.location.flags.extra && (location_default_mask(cmd.id) & DEFAULT_PARAM2)) {
            cmd.type_specific_bits |= DEFAULT_PARAM2;
        }
#endif
        if (packed_content.location.flags.type_specific_bit_0) {
            cmd.type_specific_bits |= 1U << 0;
        }
        if (packed_content.location.flags.type_specific_bit_1) {
            cmd.type_specific_bits |= 1U << 1;
        }
    } else {
        // all other options in Content are assumed to be packed:
        static_assert(sizeof(cmd.content) >= 12,
                      "content is big enough to take bytes");
        // (void *) cast to specify gcc that we know that we are copy byte into a non trivial type and leaving 4 bytes untouched
        memcpy((void *)&cmd.content, packed_content.bytes, 12);
    }

#if AP_MISSION_EXTENSIONS_ENABLED
    if (!wide_location && !_storage.read_extension(index, record, cmd.extension, cmd.has_extension)) {
        return false;
    }
#endif
    // set command's index to it's position in eeprom
    cmd.index = index;

    // return success
    return true;
}

bool AP_Mission::stored_in_location(uint16_t id)
{
    switch (id) {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_LOITER_TURNS:
    case MAV_CMD_NAV_LOITER_TIME:
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:
    case MAV_CMD_NAV_LOITER_TO_ALT:
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
    case MAV_CMD_NAV_GUIDED_ENABLE:
    case MAV_CMD_DO_SET_HOME:
    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_DO_LAND_START:
    case MAV_CMD_DO_GO_AROUND:
    case MAV_CMD_DO_SET_ROI_LOCATION:
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_PAYLOAD_PLACE:
    case MAV_CMD_CONDITION_GATE:
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
    case MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
    case MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
    case MAV_CMD_NAV_FENCE_RETURN_POINT:
    case MAV_CMD_NAV_RALLY_POINT:
    case MAV_CMD_NAV_ARC_WAYPOINT:
        return true;
    default:
        return false;
    }
}

AP_Mission_Storage::Record AP_Mission::pack_record(const Mission_Command &cmd)
{
    PackedContent packed {};
    if (stored_in_location(cmd.id)) {
        // Location is not PACKED; field-wise copy it:
        packed.location.flags.relative_alt = cmd.content.location.relative_alt;
        packed.location.flags.loiter_ccw = cmd.content.location.loiter_ccw;
        packed.location.flags.terrain_alt = cmd.content.location.terrain_alt;
        packed.location.flags.origin_alt = cmd.content.location.origin_alt;
        packed.location.flags.loiter_xtrack = cmd.content.location.loiter_xtrack;
#if AP_MISSION_EXTENSIONS_ENABLED
        packed.location.flags.extra = (cmd.type_specific_bits & location_default_mask(cmd.id) & DEFAULT_PARAM2) != 0;
#endif
        packed.location.flags.type_specific_bit_0 = (cmd.type_specific_bits & (1U<<0)) >> 0;
        packed.location.flags.type_specific_bit_1 = (cmd.type_specific_bits & (1U<<1)) >> 1;
        packed.location.alt = cmd.content.location.alt;
        packed.location.lat = cmd.content.location.lat;
        packed.location.lng = cmd.content.location.lng;
    } else {
        // all other options in Content are assumed to be packed:
        static_assert(sizeof(packed.bytes) >= 12,
                      "packed.bytes is big enough to take content");
        memcpy(packed.bytes, &cmd.content, 12);
    }

    AP_Mission_Storage::Record record;
    const bool wide_location = cmd.id >= 256 && stored_in_location(cmd.id);
    if (wide_location) {
        record.pack_location16(cmd.id, cmd.p1, packed.bytes);
    } else {
        record.pack(cmd.id, cmd.p1, packed.bytes);
    }
    return record;
}

#if AP_MISSION_INDEX_ENABLED
// reads commands for the mission index
class AP_Mission::IndexReader : public AP_Mission_Index::Reader {
public:
    explicit IndexReader(const AP_Mission &mission) : _mission(mission) {}

    bool read(uint16_t index, AP_Mission_Index::Item &item) const override
    {
        WITH_SEMAPHORE(_mission._rsem);
        AP_Mission_Storage::Record record;
        if (!_mission._storage.read(index, record)) {
            return false;
        }
        item = {};
        item.id = record.id();
        item.takeoff = _mission.is_takeoff_type_cmd(item.id);
        if (stored_in_location(item.id)) {
            Mission_Command cmd;
            if (!_mission.read_cmd_from_storage(index, cmd)) {
                return false;
            }
            item.has_location = true;
            item.loc = cmd.content.location;
        }
        return true;
    }

private:
    const AP_Mission &_mission;
};
#endif // AP_MISSION_INDEX_ENABLED

/// write_cmd_to_storage - write a command to storage
///     index is used to calculate the storage location
///     true is returned if successful
bool AP_Mission::write_cmd_to_storage(uint16_t index, const Mission_Command& cmd, bool replacing_rest)
{
    WITH_SEMAPHORE(_rsem);

    // range check cmd's index
    if (index >= num_commands_max() || _unknown_format) {
        return false;
    }

#if AP_MISSION_INDEX_ENABLED
    // an indexed command is being replaced: remember what it was
    const IndexReader reader {*this};
    const bool indexed = index >= 1 && index < _index.next();
    AP_Mission_Index::Item replaced {};
    const bool have_replaced = indexed && reader.read(index, replaced);
#endif // AP_MISSION_INDEX_ENABLED

    const auto record = pack_record(cmd);
    const bool wide_location = cmd.id >= 256 && stored_in_location(cmd.id);
#if !AP_MISSION_WIDE_CMD_ENABLED
    if (wide_location) {
        return false;
    }
#endif // AP_MISSION_WIDE_CMD_ENABLED
#if AP_MISSION_EXTENSIONS_ENABLED
    const AP_Mission_Storage::Extension wide_param {float(cmd.p1), 0, 0, 0};
    const auto *extension = cmd.has_extension ? &cmd.extension : nullptr;
    if (wide_location) {
        extension = cmd.p1 != 0 ? &wide_param : nullptr;
    }
    bool inexact = cmd.inexact;
    const bool stored = _storage.store(index, record, _cmd_total.get(), extension, inexact, wide_location, replacing_rest);
    if (inexact && !_inexact_reported) {
        _inexact_reported = true;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: some exact values were not stored");
    }
#else
    const bool stored = !wide_location && _storage.write(index, record);
#endif
    if (!stored) {
#if AP_MISSION_INDEX_ENABLED
        // the record may have changed before its extension failed
        if (indexed) {
            _index.reset();
        }
#endif // AP_MISSION_INDEX_ENABLED
        return false;
    }

#if AP_MISSION_INDEX_ENABLED
    if (indexed) {
        AP_Mission_Index::Item written {};
        if (have_replaced && reader.read(index, written)) {
            _index.replace(reader, index, replaced, written);
        } else {
            _index.reset();
        }
    }
#endif // AP_MISSION_INDEX_ENABLED

    // remember when the mission last changed
    if (index != 0) {
        // Update of home location is not a true change
        _last_change_time_ms = AP_HAL::millis();
    }

    // return success
    return true;
}

/// write_home_to_storage - writes the special purpose cmd 0 (home) to storage
///     home is taken directly from ahrs
void AP_Mission::write_home_to_storage()
{
    Mission_Command home_cmd = {};
    home_cmd.id = MAV_CMD_NAV_WAYPOINT;
    home_cmd.content.location = AP::ahrs().get_home();
    if (!write_cmd_to_storage(0, home_cmd)) {
        return;
    }

    // Make sure command total reflects that home has been added
    if (_cmd_total < 1) {
        _cmd_total.set_and_save(1);
    }
}

#if AP_MISSION_EXTENSIONS_ENABLED
// the type specific bits which only record how param4 was uploaded
static uint8_t download_yaw_bits(uint16_t id)
{
    return (location_default_mask(id) & DEFAULT_PARAM4) | (id == MAV_CMD_NAV_LAND ? LAND_ZERO_YAW : 0);
}

// The extension of a command without the values which are kept for download
// only. Such a value can be the only reason for an extension, so a command which has
// none gets the values of its base record.
static AP_Mission_Storage::Extension flown_extension(const AP_Mission::Mission_Command &cmd)
{
    AP_Mission_Storage::Extension extension {};
    if (cmd.has_extension) {
        extension = cmd.extension;
    }
    switch (cmd.id) {
    case MAV_CMD_NAV_WAYPOINT:
        if (!cmd.has_extension) {
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
            extension.param2 = LOWBYTE(cmd.p1);
            extension.param3 = HIGHBYTE(cmd.p1);
#else
            extension.param1 = cmd.p1;
#endif // APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        }
#if !APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        // only Plane flies the acceptance and pass-by distances
        extension.param2 = 0;
        extension.param3 = 0;
#endif // !APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        extension.param4 = 0;
        break;
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_TAKEOFF:
        extension.param1 = cmd.precise_p1();
        // param3 only says that there is a second block
        extension.param3 = 0;
        extension.param4 = 0;
        break;
    case MAV_CMD_NAV_LOITER_UNLIM:
        extension.param1 = cmd.precise_p1();
        extension.param3 = 0;
        break;
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_VTOL_LAND:
        extension.param3 = 0;
        break;
    }
    return extension;
}
#endif // AP_MISSION_EXTENSIONS_ENABLED

// Compares each field, because the padding between them is not set.
bool AP_Mission::Mission_Command::operator ==(const Mission_Command &b) const
{
    if (index != b.index || id != b.id || p1 != b.p1) {
        return false;
    }
#if AP_MISSION_EXTENSIONS_ENABLED
    const AP_Mission_Storage::Extension mine = flown_extension(*this);
    const AP_Mission_Storage::Extension other = flown_extension(b);
    if (((type_specific_bits ^ b.type_specific_bits) & ~download_yaw_bits(id)) != 0 ||
        memcmp(&mine, &other, sizeof(mine)) != 0) {
        return false;
    }
#else
    if (type_specific_bits != b.type_specific_bits) {
        return false;
    }
#endif // AP_MISSION_EXTENSIONS_ENABLED
    if (!AP_Mission::stored_in_location(id)) {
        // these structures are packed and use up to 12 bytes
        return memcmp((const void *)&content, (const void *)&b.content, 12) == 0;
    }
    const Location &x = content.location;
    const Location &y = b.content.location;
    return x.lat == y.lat && x.lng == y.lng && x.alt == y.alt &&
           x.relative_alt == y.relative_alt && x.loiter_ccw == y.loiter_ccw &&
           x.terrain_alt == y.terrain_alt && x.origin_alt == y.origin_alt &&
           x.loiter_xtrack == y.loiter_xtrack;
}

MAV_MISSION_RESULT AP_Mission::sanity_check_params(const mavlink_mission_item_int_t& packet)
{
#if AP_MISSION_EXTENSIONS_ENABLED
    if (packet.command == MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW) {
        // NaN means the angle or rate is unspecified. A complete pair
        // is required below before accepting a motion command.
        if (isinf(packet.param1)) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        if (isinf(packet.param2)) {
            return MAV_MISSION_INVALID_PARAM2;
        }
        if (isinf(packet.param3)) {
            return MAV_MISSION_INVALID_PARAM3;
        }
        return isinf(packet.param4) ? MAV_MISSION_INVALID_PARAM4 : MAV_MISSION_ACCEPTED;
    }
#endif
    const uint8_t allowed = location_default_mask(packet.command);
    if (!isfinite(packet.param1)) {
        return MAV_MISSION_INVALID_PARAM1;
    }
    if ((!(allowed & DEFAULT_PARAM2) && isnan(packet.param2)) || isinf(packet.param2)) {
        return MAV_MISSION_INVALID_PARAM2;
    }
    if ((!(allowed & DEFAULT_PARAM3) && isnan(packet.param3)) || isinf(packet.param3)) {
        return MAV_MISSION_INVALID_PARAM3;
    }
    if ((!(allowed & DEFAULT_PARAM4) && isnan(packet.param4)) || isinf(packet.param4)) {
        return MAV_MISSION_INVALID_PARAM4;
    }
    return MAV_MISSION_ACCEPTED;
}

#if AP_MISSION_EXTENSIONS_ENABLED
// The record for a gimbal command with an unspecified (NaN) angle or rate.
// A pitch out of range selects rates, as a record without NaN does.
static MAV_MISSION_RESULT unspecified_gimbal_target(const mavlink_mission_item_int_t &packet, AP_Mission::gimbal_manager_pitchyaw_Command &target)
{
    const bool angles = isfinite(packet.param1) && isfinite(packet.param2) &&
                        fabsf(packet.param1) <= 90 && fabsf(packet.param2) <= 360;
    const bool rates = isfinite(packet.param3) && isfinite(packet.param4);
    if (packet.x < 0 || packet.x > UINT8_MAX) {
        return MAV_MISSION_INVALID_PARAM5_X;
    }
    const bool mode_only = packet.x & (GIMBAL_MANAGER_FLAGS_RETRACT | GIMBAL_MANAGER_FLAGS_NEUTRAL);
    if (!mode_only && !angles && !rates) {
        return MAV_MISSION_INVALID;
    }
    target.pitch_angle_deg = angles ? packet.param1 : 127;
    target.yaw_angle_deg = angles ? packet.param2 : 0;
    target.pitch_rate_degs = rates ? constrain_float(packet.param3, -128, 127) : 0;
    target.yaw_rate_degs = rates ? constrain_float(packet.param4, -128, 127) : 0;
    target.flags = packet.x;
    target.gimbal_id = packet.z;
    return MAV_MISSION_ACCEPTED;
}

// Add an extension to a converted command if its record does not hold the
// exact values which were sent. The record is not changed, so a command
// whose extension is not stored is flown and downloaded as it is by
// firmware without extensions.
static void add_exact_values(const mavlink_mission_item_int_t &packet, const mavlink_mission_item_int_t &input_packet, AP_Mission::Mission_Command &cmd)
{
    AP_Mission_Storage::Extension extension {};
    bool needed = false;
    // compare without raising a floating point exception for NaN
    const auto differs = [](float a, float b) { return !isnan(a) && !isnan(b) && (a < b || a > b); };
    const auto nonzero = [](float value) { return fpclassify(value) != FP_ZERO; };
    const auto optional_value = [](float value) { return isnan(value) ? 0.0f : value; };
    // one value, of which the record holds this much
    const auto scalar = [&](float value, float held) {
        extension.param1 = value;
        needed = differs(value, held);
    };
    // two values which the record does not hold
    const auto pair = [&](float first, float second) {
        extension.param1 = first;
        extension.param3 = second;
        needed = nonzero(first) || nonzero(second);
    };
    switch (cmd.id) {
    case MAV_CMD_NAV_WAYPOINT: {
        const float yaw = optional_value(packet.param4);
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        needed = nonzero(packet.param1) || differs(packet.param2, LOWBYTE(cmd.p1)) ||
                 differs(packet.param3, HIGHBYTE(cmd.p1)) || nonzero(yaw);
#else
        needed = differs(packet.param1, cmd.p1) || nonzero(packet.param2) || nonzero(packet.param3) || nonzero(yaw);
#endif // APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        extension = {packet.param1, packet.param3, packet.param2, packet.param4};
        break;
    }
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_LOITER_TO_ALT: {
        const bool unlimited = cmd.id == MAV_CMD_NAV_LOITER_UNLIM;
        const float radius = fabsf(unlimited ? packet.param3 : packet.param2);
        const float other = unlimited ? optional_value(packet.param4) : packet.param1;
        extension = {radius, other, 0, 0};
        needed = differs(radius, cmd.p1) || nonzero(other);
        break;
    }
    case MAV_CMD_NAV_LOITER_TURNS:
        extension = {packet.param1, packet.param3, 0, 0};
        needed = differs(packet.param1, cmd.get_loiter_turns()) ||
                 differs(fabsf(packet.param3), cmd.get_loiter_radius_m());
        break;
    case MAV_CMD_NAV_LOITER_TIME:
        // the record only holds the direction of the radius
        extension = {packet.param1, packet.param3, 0, 0};
        needed = differs(packet.param1, cmd.p1) ||
                 differs(packet.param3, cmd.content.location.loiter_ccw ? -1 : 1);
        break;
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_TAKEOFF: {
        const bool land = cmd.id == MAV_CMD_NAV_LAND;
        const float option = land ? packet.param2 : packet.param3;
        const float yaw = optional_value(packet.param4);
        float held_yaw = 0;
        if (land && is_zero(yaw)) {
            // the record of a landing downloads as a yaw of one or minus one
            if (!isnan(packet.param4)) {
                cmd.type_specific_bits |= LAND_ZERO_YAW;
            }
        } else if (land) {
            held_yaw = yaw < 0 ? -1 : 1;
        }
        extension.param1 = packet.param1;
        needed = differs(packet.param1, cmd.p1);
        if (nonzero(option) || differs(yaw, held_yaw)) {
            // a one says that there is a second pair
            extension = {packet.param1, 1, option, yaw};
            needed = true;
        }
        break;
    }
    case MAV_CMD_NAV_ARC_WAYPOINT:
        scalar(fabsf(packet.param1), cmd.p1);
        break;
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
    case MAV_CMD_DO_GUIDED_LIMITS:
    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
        scalar(packet.param1, cmd.p1);
        break;
    case MAV_CMD_NAV_ALTITUDE_WAIT:
        scalar(packet.param3, cmd.content.altitude_wait.wiggle_time);
        break;
    case MAV_CMD_DO_ENGINE_CONTROL:
        scalar(packet.param3, cmd.content.do_engine_control.height_delay_cm * 0.01f);
        break;
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        scalar(packet.param1, cmd.p1 * 0.01f);
        break;
#endif // AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET: {
        const auto &offset = cmd.content.wpnext_offset;
        scalar(packet.z, offset.yaw_offset_cd * 0.01);
        cmd.inexact = offset.pitch_offset_cd / 100 != packet.x || offset.roll_offset_cd / 100 != packet.y;
        break;
    }
#endif // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    // values which no vehicle uses
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        pair(packet.param2, optional_value(packet.param4));
        break;
    case MAV_CMD_NAV_VTOL_LAND:
        pair(optional_value(packet.param3), optional_value(packet.param4));
        break;
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:
        pair(packet.param2, packet.param3);
        break;
#endif // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_GO_AROUND:
        scalar(packet.param1, 0);
        break;
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
        pair(packet.param2, isnan(input_packet.param4) ? NAN : 0);
        break;
    case MAV_CMD_DO_FENCE_ENABLE:
    case MAV_CMD_DO_AUTOTUNE_ENABLE:
    case MAV_CMD_DO_VTOL_TRANSITION:
        scalar(packet.param2, 0);
        break;
    case MAV_CMD_DO_DIGICAM_CONTROL:
        scalar(packet.z, 0);
        break;
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:
        extension = {packet.param4, packet.z, 0, 0};
        memcpy(&extension.param2, &packet.x, sizeof(packet.x));
        memcpy(&extension.param4, &packet.y, sizeof(packet.y));
        needed = nonzero(packet.param4) || packet.x != 0 || packet.y != 0 ||
                 differs(packet.z, MAV_MOUNT_MODE_MAVLINK_TARGETING);
        break;
#endif // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    // device ids which were not given
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
    case MAV_CMD_SET_CAMERA_ZOOM:
    case MAV_CMD_SET_CAMERA_FOCUS:
    case MAV_CMD_VIDEO_START_CAPTURE:
    case MAV_CMD_VIDEO_STOP_CAPTURE:
        extension.param1 = NAN;
        needed = isnan(input_packet.param1) || isnan(input_packet.param2) || isnan(input_packet.param3);
        break;
    case MAV_CMD_NAV_SCRIPT_TIME:
    case MAV_CMD_NAV_ATTITUDE_TIME:
    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW: {
        mavlink_mission_item_int_t held {};
        if (!AP_Mission::mission_cmd_to_mavlink_int(cmd, held)) {
            return;
        }
        // Integer zero represents either sign of zero. Every other value is
        // kept, even one smaller than FLT_EPSILON.
        const auto canonical = [](float v) { return fpclassify(v) == FP_ZERO ? 0.0f : v; };
        const AP_Mission_Storage::Extension base {held.param1, held.param3, held.param2, held.param4};
        extension = {canonical(packet.param1), canonical(packet.param3), canonical(packet.param2), canonical(packet.param4)};
        needed = memcmp(&base, &extension, sizeof(extension)) != 0;
        cmd.inexact = held.x != packet.x || (cmd.id == MAV_CMD_NAV_SCRIPT_TIME && held.y != packet.y);
        break;
    }
    }
    if (!needed) {
        return;
    }
    if (!extension.valid(cmd.id)) {
        // out of the range which an extension may hold
        cmd.inexact = true;
        return;
    }
    cmd.extension = extension;
    cmd.has_extension = true;
}
#endif // AP_MISSION_EXTENSIONS_ENABLED

// mavlink_int_to_mission_cmd - converts mavlink message to an AP_Mission::Mission_Command object which can be stored to eeprom
//  return MAV_MISSION_ACCEPTED on success, MAV_MISSION_RESULT error on failure
MAV_MISSION_RESULT AP_Mission::mavlink_int_to_mission_cmd(const mavlink_mission_item_int_t& input_packet, AP_Mission::Mission_Command& cmd)
{
    mavlink_mission_item_int_t packet = input_packet;
    float *selector = nullptr;
    MAV_MISSION_RESULT selector_error = MAV_MISSION_INVALID_PARAM1;
    switch (packet.command) {
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
        if (isnan(packet.param1)) {
            packet.param1 = 0;
        }
        FALLTHROUGH;
    case MAV_CMD_IMAGE_START_CAPTURE:
    case MAV_CMD_IMAGE_STOP_CAPTURE:
    case MAV_CMD_SET_CAMERA_SOURCE:
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
        selector = &packet.param1;
        break;
    case MAV_CMD_SET_CAMERA_ZOOM:
    case MAV_CMD_SET_CAMERA_FOCUS:
    case MAV_CMD_VIDEO_START_CAPTURE:
        if (isnan(packet.param3)) {
            packet.param3 = 0;
        }
        selector = &packet.param3;
        selector_error = MAV_MISSION_INVALID_PARAM3;
        break;
    case MAV_CMD_VIDEO_STOP_CAPTURE:
        if (isnan(packet.param2)) {
            packet.param2 = 0;
        }
        selector = &packet.param2;
        selector_error = MAV_MISSION_INVALID_PARAM2;
        break;
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
        if (isnan(packet.param4)) {
            packet.param4 = 0;
        }
        selector = &packet.param4;
        selector_error = MAV_MISSION_INVALID_PARAM4;
        break;
    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
        if (isnan(packet.z)) {
            packet.z = 0;
        }
        selector = &packet.z;
        selector_error = MAV_MISSION_INVALID_PARAM7;
        break;
    default:
        break;
    }
    if (selector != nullptr && (!isfinite(*selector) || *selector < 0 || *selector > 255 || *selector > floorf(*selector))) {
        return selector_error;
    }
    cmd = {};

    // command's position in mission list and mavlink id
    cmd.index = packet.seq;
    cmd.id = packet.command;
    cmd.content.location = {};

    MAV_MISSION_RESULT param_check = sanity_check_params(packet);
    if (param_check != MAV_MISSION_ACCEPTED) {
        return param_check;
    }

    // command specific conversions from mavlink packet to mission command
    switch (cmd.id) {

    case 0 ... 1:
        // these are reserved for storing 16 bit command IDs
        return MAV_MISSION_INVALID;

    case MAV_CMD_NAV_WAYPOINT: {                        // MAV ID: 16
        /*
          the 15 byte limit means we can't fit both delay and radius
          in the cmd structure. When we expand the mission structure
          we can do this properly
         */
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        // acceptance radius in meters and pass by distance in meters
        uint16_t acp = packet.param2;           // param 2 is acceptance radius in meters is held in low p1
        uint16_t passby = packet.param3;        // param 3 is pass by distance in meters is held in high p1

        // limit to 255 so it does not wrap during the shift or mask operation
        passby = MIN(0xFF,passby);
        acp = MIN(0xFF,acp);

        cmd.p1 = (passby << 8) | (acp & 0x00FF);
#else
        // delay at waypoint in seconds (this is for copters???)
        // reject invalid param1 values to prevent floating point exception
        if (packet.param1 < 0 || packet.param1 > UINT16_MAX) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        cmd.p1 = (uint16_t)packet.param1;
#endif
    }
    break;

    case MAV_CMD_NAV_LOITER_UNLIM:                      // MAV ID: 17
        cmd.p1 = fabsf(packet.param3);                  // store radius as 16bit since no other params are competing for space
        cmd.content.location.loiter_ccw = (packet.param3 < 0);    // -1 = counter clockwise, +1 = clockwise
        break;

    case MAV_CMD_NAV_LOITER_TURNS: {                    // MAV ID: 18
        // number of turns is stored in the lowest bits. Number of
        // turns 0 < N < 1 are stored multiplied by 256 and a bit set
        // in storage so that on retrieval they are divided by 256.
        // Radii below 255m are stored in the top 8 bits as an 8-bit integer.
        // Radii above 255m are stored divided by 10 and a bit set in
        // storage so that on retrieval they are multiplied by 10
        float param1_stored = packet.param1;
        if (param1_stored > 0 && param1_stored < 1) {
            param1_stored *= 256.0;
            cmd.type_specific_bits |= (1U << 1);
        }
        cmd.p1 = MIN(255, param1_stored); // store number of times to circle in low p1
        uint8_t radius_m;
        const float abs_radius = fabsf(packet.param3);
        if (abs_radius <= 255) {
            radius_m = abs_radius;
        } else {
            radius_m = MIN(255, abs_radius * 0.1);
            cmd.type_specific_bits |= (1U << 0);
        }
        cmd.p1 |= (radius_m<<8);   // store radius in high byte of p1
        cmd.content.location.loiter_ccw = (packet.param3 < 0);
        cmd.content.location.loiter_xtrack = (packet.param4 > 0); // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
    }
    break;

    case MAV_CMD_NAV_LOITER_TIME:                       // MAV ID: 19
        cmd.p1 = packet.param1;                         // loiter time in seconds uses all 16 bits, 8bit seconds is too small. No room for radius.
        cmd.content.location.loiter_ccw = (packet.param3 < 0);
        cmd.content.location.loiter_xtrack = (packet.param4 > 0); // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
        break;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:                  // MAV ID: 20
        break;

    case MAV_CMD_NAV_LAND:                              // MAV ID: 21
        cmd.p1 = packet.param1;                         // abort target altitude(m)  (plane only)
        if (!isnan(packet.param4)) {
            cmd.content.location.loiter_ccw = is_negative(packet.param4); // yaw direction, (plane deepstall only)
        }
        break;

    case MAV_CMD_NAV_TAKEOFF:                           // MAV ID: 22
        cmd.p1 = packet.param1;                         // minimum pitch (plane only)
        break;

    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:           // MAV ID: 30
        cmd.p1 = packet.param1;                         // Climb/Descend
        // 0 = Neutral, cmd complete at +/- 5 of indicated alt.
        // 1 = Climb, cmd complete at or above indicated alt.
        // 2 = Descend, cmd complete at or below indicated alt.
        break;

    case MAV_CMD_NAV_LOITER_TO_ALT:                     // MAV ID: 31
        cmd.p1 = fabsf(packet.param2);                  // param2 is radius in meters
        cmd.content.location.loiter_ccw = (packet.param2 < 0);
        cmd.content.location.loiter_xtrack = (packet.param4 > 0); // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
        break;

    case MAV_CMD_NAV_ARC_WAYPOINT:                      // MAV ID: 36
        cmd.content.location.loiter_ccw = is_negative(packet.param1); // re-use loiter_cw for arc direction
        cmd.p1 = fabsf(packet.param1);                  // arc angle in deg
        break;

    case MAV_CMD_NAV_SPLINE_WAYPOINT:                   // MAV ID: 82
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        return MAV_MISSION_UNSUPPORTED;
#else
        cmd.p1 = packet.param1;                         // delay at waypoint in seconds
        break;
#endif

    case MAV_CMD_NAV_GUIDED_ENABLE:                     // MAV ID: 92
        cmd.p1 = packet.param1;                         // on/off. >0.5 means "on", hand-over control to external controller
        break;

    case MAV_CMD_NAV_DELAY:                            // MAV ID: 93
        cmd.content.nav_delay.seconds = packet.param1; // delay in seconds
        cmd.content.nav_delay.hour_utc = packet.param2;// absolute time's hour (utc)
        cmd.content.nav_delay.min_utc = packet.param3;// absolute time's min (utc)
        cmd.content.nav_delay.sec_utc = packet.param4; // absolute time's second (utc)
        break;

#if AP_MISSION_WIDE_CMD_ENABLED
    case MAV_CMD_CONDITION_GATE:
        // Geometry zero is the plane perpendicular to the active leg.
        if (fpclassify(packet.param1) != FP_ZERO) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        if (packet.param2 < 0 || packet.param2 > 1 || packet.param2 > floorf(packet.param2)) {
            return MAV_MISSION_INVALID_PARAM2;
        }
        cmd.type_specific_bits = uint8_t(packet.param2);
        break;
#endif // AP_MISSION_WIDE_CMD_ENABLED

    case MAV_CMD_CONDITION_DELAY:                       // MAV ID: 112
        cmd.content.delay.seconds = packet.param1;      // delay in seconds
        break;

    case MAV_CMD_CONDITION_DISTANCE:                    // MAV ID: 114
        cmd.content.distance.meters = packet.param1;    // distance in meters from next waypoint
        break;

    case MAV_CMD_CONDITION_YAW:                         // MAV ID: 115
        cmd.content.yaw.angle_deg = packet.param1;      // target angle in degrees
        cmd.content.yaw.turn_rate_dps = packet.param2;  // 0 = use default turn rate otherwise specific turn rate in deg/sec
        cmd.content.yaw.direction = packet.param3;      // -1 = ccw, +1 = cw
        cmd.content.yaw.relative_angle = packet.param4; // lng=0: absolute angle provided, lng=1: relative angle provided
        break;

    case MAV_CMD_DO_JUMP:                               // MAV ID: 177
    case MAV_CMD_DO_JUMP_TAG:                           // MAV ID: 601
        cmd.content.jump.target = packet.param1;        // jump-to command/tag number
        cmd.content.jump.num_times = packet.param2;     // repeat count
        break;

    case MAV_CMD_JUMP_TAG:                              // MAV ID: 600
        cmd.content.jump.target = packet.param1;        // jump-to tag number
        break;

    case MAV_CMD_DO_CHANGE_SPEED:                       // MAV ID: 178
        cmd.content.speed.speed_type = packet.param1;   // 0 = airspeed, 1 = ground speed
        cmd.content.speed.target_ms = packet.param2;    // target speed in m/s
        cmd.content.speed.throttle_pct = packet.param3; // throttle as a percentage from 1 ~ 100%
        break;

    case MAV_CMD_DO_SET_HOME:
        cmd.p1 = packet.param1;                         // p1=1 means use current location, p1=0 means use provided location
        break;

    case MAV_CMD_DO_SET_RELAY:                          // MAV ID: 181
        cmd.content.relay.num = packet.param1;          // relay number
        cmd.content.relay.state = packet.param2;        // 0:off, 1:on
        break;

    case MAV_CMD_DO_REPEAT_RELAY:                       // MAV ID: 182
        cmd.content.repeat_relay.num = packet.param1;           // relay number
        cmd.content.repeat_relay.repeat_count = packet.param2;  // count
        cmd.content.repeat_relay.cycle_time = packet.param3;    // time converted from seconds to milliseconds
        break;

    case MAV_CMD_DO_SET_SERVO:                          // MAV ID: 183
        cmd.content.servo.channel = packet.param1;      // channel
        cmd.content.servo.pwm = packet.param2;          // PWM
        break;

    case MAV_CMD_DO_REPEAT_SERVO:                       // MAV ID: 184
        cmd.content.repeat_servo.channel = packet.param1;      // channel
        cmd.content.repeat_servo.pwm = packet.param2;          // PWM
        cmd.content.repeat_servo.repeat_count = packet.param3; // count
        cmd.content.repeat_servo.cycle_time = packet.param4;   // time in seconds
        break;

    case MAV_CMD_DO_RETURN_PATH_START:                  // MAV ID: 188
    case MAV_CMD_DO_LAND_START:                         // MAV ID: 189
        break;

    case MAV_CMD_DO_GO_AROUND:                          // MAV ID: 191
        break;

    case MAV_CMD_DO_SET_ROI_LOCATION:                   // MAV ID: 195
    case MAV_CMD_DO_SET_ROI_NONE:                       // MAV ID: 197
        cmd.p1 = packet.param1;                         // gimbal device id
        break;

#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:                            // MAV ID: 201
        cmd.p1 = packet.param1;                         // 0 = no roi, 1 = next waypoint, 2 = waypoint number, 3 = fixed location, 4 = given target (not supported)
        break;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED

    case MAV_CMD_DO_DIGICAM_CONFIGURE:                  // MAV ID: 202
        cmd.content.digicam_configure.shooting_mode = packet.param1;
        cmd.content.digicam_configure.shutter_speed = packet.param2;
        cmd.content.digicam_configure.aperture = packet.param3;
        cmd.content.digicam_configure.ISO = packet.param4;
        cmd.content.digicam_configure.exposure_type = packet.x;
        cmd.content.digicam_configure.cmd_id = packet.y;
        cmd.content.digicam_configure.engine_cutoff_time = packet.z;
        break;

    case MAV_CMD_DO_DIGICAM_CONTROL:                    // MAV ID: 203
        cmd.content.digicam_control.session = packet.param1;
        cmd.content.digicam_control.zoom_pos = packet.param2;
        cmd.content.digicam_control.zoom_step = packet.param3;
        cmd.content.digicam_control.focus_lock = packet.param4;
        cmd.content.digicam_control.shooting_cmd = packet.x;
        cmd.content.digicam_control.cmd_id = packet.y;
        break;

#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:                      // MAV ID: 205
        // TODO: this is only valid if packet.z == MAV_MOUNT_MODE_MAVLINK_TARGETING
        cmd.content.mount_control.pitch = packet.param1;
        cmd.content.mount_control.roll = packet.param2;
        cmd.content.mount_control.yaw = packet.param3;
        break;
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED

    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:                 // MAV ID: 206
        cmd.content.cam_trigg_dist.meters = packet.param1;  // distance between camera shots in meters
        cmd.content.cam_trigg_dist.trigger = packet.param3; // when enabled, camera triggers once immediately
        cmd.content.cam_trigg_dist.camera_id = packet.param4; // which camera to trigger
        break;

    case MAV_CMD_DO_FENCE_ENABLE:                       // MAV ID: 207
        cmd.p1 = packet.param1;                         // action 0=disable, 1=enable, 2=disable floor
        break;

    case MAV_CMD_DO_AUX_FUNCTION:
        cmd.content.auxfunction.function = packet.param1;
        cmd.content.auxfunction.switchpos = packet.param2;
        break;

    case MAV_CMD_DO_PARACHUTE:                         // MAV ID: 208
        cmd.p1 = packet.param1;                        // action 0=disable, 1=enable, 2=release.  See PARACHUTE_ACTION enum
        break;

    case MAV_CMD_DO_INVERTED_FLIGHT:                    // MAV ID: 210
        cmd.p1 = packet.param1;                         // normal=0 inverted=1
        break;

#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:                            // MAV ID: 211
        cmd.content.gripper.num = packet.param1;        // gripper number
        cmd.content.gripper.action = packet.param2;     // action 0=release, 1=grab.  See GRIPPER_ACTION enum
        break;
#endif

    case MAV_CMD_DO_GUIDED_LIMITS:                      // MAV ID: 222
        cmd.p1 = packet.param1;                         // max time in seconds the external controller will be allowed to control the vehicle
        cmd.content.guided_limits.alt_min = packet.param2;  // min alt below which the command will be aborted.  0 for no lower alt limit
        cmd.content.guided_limits.alt_max = packet.param3;  // max alt above which the command will be aborted.  0 for no upper alt limit
        cmd.content.guided_limits.horiz_max = packet.param4;// max horizontal distance the vehicle can move before the command will be aborted.  0 for no horizontal limit
        break;

    case MAV_CMD_DO_AUTOTUNE_ENABLE:                    // MAV ID: 211
        cmd.p1 = packet.param1;                         // disable=0 enable=1
        break;

    case MAV_CMD_NAV_ALTITUDE_WAIT:                     // MAV ID: 83
        cmd.content.altitude_wait.altitude = packet.param1;
        cmd.content.altitude_wait.descent_rate = packet.param2;
        cmd.content.altitude_wait.wiggle_time = packet.param3;
        break;

    case MAV_CMD_NAV_VTOL_TAKEOFF:
        break;

    case MAV_CMD_NAV_VTOL_LAND:
        cmd.p1 = (NAV_VTOL_LAND_OPTIONS)packet.param1;
        break;

    case MAV_CMD_DO_VTOL_TRANSITION:
        cmd.content.do_vtol_transition.target_state = packet.param1;
        break;

    case MAV_CMD_DO_SET_REVERSE:
        cmd.p1 = packet.param1; // 0 = forward, 1 = reverse
        break;

    case MAV_CMD_DO_ENGINE_CONTROL:
        cmd.content.do_engine_control.start_control = (packet.param1>0);
        cmd.content.do_engine_control.cold_start = (packet.param2>0);
        cmd.content.do_engine_control.height_delay_cm = packet.param3*100;
        cmd.content.do_engine_control.allow_disarmed_start = (((uint32_t)packet.param4) & ENGINE_CONTROL_OPTIONS_ALLOW_START_WHILE_DISARMED) != 0;
        break;

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        cmd.p1 = packet.param1*100; // copy max-descend parameter (m->cm)
        break;
#endif

    case MAV_CMD_NAV_SET_YAW_SPEED:
        cmd.content.set_yaw_speed.angle_deg = packet.param1;        // target angle in degrees
        cmd.content.set_yaw_speed.speed = packet.param2;            // speed in meters/second
        cmd.content.set_yaw_speed.relative_angle = packet.param3;   // 0 = absolute angle, 1 = relative angle
        break;

    case MAV_CMD_DO_WINCH:                              // MAV ID: 42600
        cmd.content.winch.num = packet.param1;          // winch number
        cmd.content.winch.action = packet.param2;       // action (0 = relax, 1 = length control, 2 = rate control).  See WINCH_ACTION enum
        cmd.content.winch.release_length = packet.param3;   // cable distance to unwind in meters, negative numbers to wind in cable
        cmd.content.winch.release_rate = packet.param4; // release rate in meters/second
        break;

    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
        cmd.p1 = packet.param1; // Resume repeat distance (m)
        break;

    case MAV_CMD_DO_SPRAYER:
        cmd.p1 = packet.param1;                        // action 0=disable, 1=enable
        break;

    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
        cmd.p1 = packet.param1;
        cmd.content.scripting.p1 = packet.param2;
        cmd.content.scripting.p2 = packet.param3;
        cmd.content.scripting.p3 = packet.param4;
        break;

#if AP_EXTERNAL_BINDING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        cmd.content.nav_script_time.command = packet.param1;
        cmd.content.nav_script_time.timeout_s = packet.param2;
        cmd.content.nav_script_time.arg1.set(packet.param3);
        cmd.content.nav_script_time.arg2.set(packet.param4);
        cmd.content.nav_script_time.arg3 = int16_t(packet.x);
        cmd.content.nav_script_time.arg4 = int16_t(packet.y);
        break;
#endif

    case MAV_CMD_NAV_ATTITUDE_TIME:
        cmd.content.nav_attitude_time.time_sec = constrain_float(packet.param1, 0, UINT16_MAX);
        cmd.content.nav_attitude_time.roll_deg = (fabsf(packet.param2) <= 180) ? packet.param2 : 0;
        cmd.content.nav_attitude_time.pitch_deg = (fabsf(packet.param3) <= 90) ? packet.param3 : 0;
        cmd.content.nav_attitude_time.yaw_deg = ((packet.param4 >= -180) && (packet.param4 <= 360)) ? packet.param4 : 0;
        cmd.content.nav_attitude_time.climb_rate = packet.x;
        break;

    case MAV_CMD_DO_PAUSE_CONTINUE:
        cmd.p1 = packet.param1;
        break;

    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
#if AP_MISSION_EXTENSIONS_ENABLED
        if (isnan(packet.param1) || isnan(packet.param2) || isnan(packet.param3) || isnan(packet.param4)) {
            // only an extension can hold an unspecified angle or rate
            const MAV_MISSION_RESULT result = unspecified_gimbal_target(packet, cmd.content.gimbal_manager_pitchyaw);
            if (result != MAV_MISSION_ACCEPTED) {
                return result;
            }
            break;
        }
#endif // AP_MISSION_EXTENSIONS_ENABLED
        cmd.content.gimbal_manager_pitchyaw.pitch_angle_deg = packet.param1;
        cmd.content.gimbal_manager_pitchyaw.yaw_angle_deg = packet.param2;
        cmd.content.gimbal_manager_pitchyaw.pitch_rate_degs = packet.param3;
        cmd.content.gimbal_manager_pitchyaw.yaw_rate_degs = packet.param4;
        cmd.content.gimbal_manager_pitchyaw.flags = packet.x;
        cmd.content.gimbal_manager_pitchyaw.gimbal_id = packet.z;
        break;

    case MAV_CMD_IMAGE_START_CAPTURE:
        cmd.content.image_start_capture.instance = packet.param1;
        cmd.content.image_start_capture.interval_s = packet.param2;
        cmd.content.image_start_capture.total_num_images = packet.param3;
        cmd.content.image_start_capture.start_seq_number = packet.param4;
        break;

    case MAV_CMD_IMAGE_STOP_CAPTURE:
        cmd.p1 = packet.param1;
        break;

    case MAV_CMD_SET_CAMERA_ZOOM:
        cmd.content.set_camera_zoom.zoom_type = packet.param1;
        cmd.content.set_camera_zoom.zoom_value = packet.param2;
        cmd.content.set_camera_zoom.camera_id = packet.param3;
        break;

    case MAV_CMD_SET_CAMERA_FOCUS:
        cmd.content.set_camera_focus.focus_type = packet.param1;
        cmd.content.set_camera_focus.focus_value = packet.param2;
        cmd.content.set_camera_focus.camera_id = packet.param3;
        break;

    case MAV_CMD_SET_CAMERA_SOURCE:
        cmd.content.set_camera_source.instance = packet.param1;
        cmd.content.set_camera_source.primary_source = packet.param2;
        cmd.content.set_camera_source.secondary_source = packet.param3;
        break;

    case MAV_CMD_VIDEO_START_CAPTURE:
        if (!isfinite(packet.param1) || packet.param1 < 0 || packet.param1 > 255 || packet.param1 > floorf(packet.param1)) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        if (!isfinite(packet.param2) || packet.param2 < 0) {
            return MAV_MISSION_INVALID_PARAM2;
        }
        cmd.content.video_start_capture.video_stream_id = packet.param1;
        cmd.content.video_start_capture.camera_id = packet.param3;
        cmd.content.video_start_capture.status_frequency = packet.param2;
        break;

    case MAV_CMD_VIDEO_STOP_CAPTURE:
        if (!isfinite(packet.param1) || packet.param1 < 0 || packet.param1 > 255 || packet.param1 > floorf(packet.param1)) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        cmd.content.video_stop_capture.video_stream_id = packet.param1;
        cmd.content.video_stop_capture.camera_id = packet.param2;
        break;

#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
        cmd.content.wpnext_offset.gimbal_id = packet.param1;
        cmd.content.wpnext_offset.roll_offset_cd = packet.y * 100;
        cmd.content.wpnext_offset.pitch_offset_cd = packet.x * 100;
        cmd.content.wpnext_offset.yaw_offset_cd = packet.z * 100;
        break;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

    default:
        // unrecognised command
        return MAV_MISSION_UNSUPPORTED;
    }

#if AP_MISSION_EXTENSIONS_ENABLED
    add_exact_values(packet, input_packet, cmd);
#endif // AP_MISSION_EXTENSIONS_ENABLED

    // copy location from mavlink to command
    if (stored_in_location(cmd.id)) {
#if AP_MISSION_EXTENSIONS_ENABLED
        const uint8_t defaults = (isnan(packet.param2) ? DEFAULT_PARAM2 : 0) |
                                 (isnan(packet.param3) ? DEFAULT_PARAM3 : 0) |
                                 (isnan(packet.param4) ? DEFAULT_PARAM4 : 0);
        cmd.type_specific_bits |= defaults & location_default_mask(cmd.id);
#endif

        // sanity check location
        if (!check_lat(packet.x)) {
            return MAV_MISSION_INVALID_PARAM5_X;
        }
        if (!check_lng(packet.y)) {
            return MAV_MISSION_INVALID_PARAM6_Y;
        }
        if (isnan(packet.z) || fabsf(packet.z) >= LOCATION_ALT_MAX_M) {
            return MAV_MISSION_INVALID_PARAM7;
        }

        cmd.content.location.lat = packet.x;
        cmd.content.location.lng = packet.y;

        Location::AltFrame frame;
        switch (packet.frame) {

        case MAV_FRAME_MISSION:
        case MAV_FRAME_GLOBAL:
#if AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
        case MAV_FRAME_GLOBAL_INT:
#endif  // AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
            frame = Location::AltFrame::ABSOLUTE;
            break;

        case MAV_FRAME_GLOBAL_RELATIVE_ALT:
#if AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
        case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
#endif  // AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
            frame = Location::AltFrame::ABOVE_HOME;
            break;

#if AP_TERRAIN_AVAILABLE
        case MAV_FRAME_GLOBAL_TERRAIN_ALT:
#if AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
        case MAV_FRAME_GLOBAL_TERRAIN_ALT_INT:
#endif  // AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
            frame = Location::AltFrame::ABOVE_TERRAIN;
            break;
#endif

        default:
            return MAV_MISSION_UNSUPPORTED_FRAME;
        }
#if AP_MISSION_EXTENSIONS_ENABLED
        // the nearest centimetre, where set_alt_m() truncates
        cmd.content.location.set_alt_cm(lroundf(packet.z * 100.0f), frame);
#else
        cmd.content.location.set_alt_m(packet.z, frame);
#endif // AP_MISSION_EXTENSIONS_ENABLED
    }

    // if we got this far then it must have been successful
    return MAV_MISSION_ACCEPTED;
}

MAV_MISSION_RESULT AP_Mission::convert_MISSION_ITEM_to_MISSION_ITEM_INT(const mavlink_mission_item_t &packet,
        mavlink_mission_item_int_t &mav_cmd)
{
    // TODO: rename mav_cmd to mission_item_int
    // TODO: rename packet to mission_item
    mav_cmd.param1 = packet.param1;
    mav_cmd.param2 = packet.param2;
    mav_cmd.param3 = packet.param3;
    mav_cmd.param4 = packet.param4;
    mav_cmd.z = packet.z;
    mav_cmd.seq = packet.seq;
    mav_cmd.command = packet.command;
    mav_cmd.target_system = packet.target_system;
    mav_cmd.target_component = packet.target_component;
    mav_cmd.frame = packet.frame;
    mav_cmd.current = packet.current;
    mav_cmd.autocontinue = packet.autocontinue;
    mav_cmd.mission_type = packet.mission_type;

    /*
      the strategy for handling both MISSION_ITEM and MISSION_ITEM_INT
      is to pass the lat/lng in MISSION_ITEM_INT straight through, and
      for MISSION_ITEM multiply by 1e7 here. We need an exception for
      any commands which use the x and y fields not as
      latitude/longitude.
     */
    if (!cmd_has_location(packet.command)) {
        mav_cmd.x = packet.x;
        mav_cmd.y = packet.y;

    } else {
         //these commands use x and y as lat/lon. We need to
        // multiply by 1e7 to convert to int32_t
        if (!check_lat(packet.x)) {
            return MAV_MISSION_INVALID_PARAM5_X;
        }
        if (!check_lng(packet.y)) {
            return MAV_MISSION_INVALID_PARAM6_Y;
        }
        mav_cmd.x = packet.x * 1.0e7f;
        mav_cmd.y = packet.y * 1.0e7f;
    }

    return MAV_MISSION_ACCEPTED;
}

MAV_MISSION_RESULT AP_Mission::convert_MISSION_ITEM_INT_to_MISSION_ITEM(const mavlink_mission_item_int_t &item_int,
        mavlink_mission_item_t &item)
{
    item.param1 = item_int.param1;
    item.param2 = item_int.param2;
    item.param3 = item_int.param3;
    item.param4 = item_int.param4;
    item.z = item_int.z;
    item.seq = item_int.seq;
    item.command = item_int.command;
    item.target_system = item_int.target_system;
    item.target_component = item_int.target_component;
    item.frame = item_int.frame;
    item.current = item_int.current;
    item.autocontinue = item_int.autocontinue;
    item.mission_type = item_int.mission_type;

    if (!cmd_has_location(item_int.command)) {
        item.x = item_int.x;
        item.y = item_int.y;

    } else {
        // These commands use x and y as lat/lon. We need to
        // multiply by 1e-7 to convert to float
        item.x = item_int.x * 1.0e-7f;
        item.y = item_int.y * 1.0e-7f;
        if (!check_lat(item.x)) {
            return MAV_MISSION_INVALID_PARAM5_X;
        }
        if (!check_lng(item.y)) {
            return MAV_MISSION_INVALID_PARAM6_Y;
        }
    }

    return MAV_MISSION_ACCEPTED;
}

// mission_cmd_to_mavlink_int - converts an AP_Mission::Mission_Command object to a mavlink message which can be sent to the GCS
//  return true on success, false on failure
//  NOTE: callers to this method current fill parts of "packet" in before calling this method, so do NOT attempt to zero the entire packet in here
bool AP_Mission::mission_cmd_to_mavlink_int(const AP_Mission::Mission_Command& cmd, mavlink_mission_item_int_t& packet)
{
    // Make sure return packed is zeroed
    // Strictly params 1 to 4 and alt should be defaulted to NaN
    // x and y should be defaulted to INT32_MAX
    packet = {
        seq: cmd.index,
        command: cmd.id,
        autocontinue: 1,
    };

    // command specific conversions from mission command to mavlink packet
    switch (cmd.id) {
    case 0:
        // this is reserved for 16 bit command IDs
        return false;

    case MAV_CMD_NAV_WAYPOINT:                          // MAV ID: 16
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
        // acceptance radius in meters

        packet.param2 = LOWBYTE(cmd.p1);        // param 2 is acceptance radius in meters is held in low p1
        packet.param3 = HIGHBYTE(cmd.p1);       // param 3 is pass by distance in meters is held in high p1
#else
        // delay at waypoint in seconds
        packet.param1 = cmd.p1;
#endif
#if AP_MISSION_EXTENSIONS_ENABLED
        if (cmd.has_extension) {
            packet.param1 = cmd.extension.param1;
            packet.param2 = cmd.extension.param2;
            packet.param3 = cmd.extension.param3;
            packet.param4 = cmd.extension.param4;
        }
#endif
        break;

    case MAV_CMD_NAV_LOITER_UNLIM:                      // MAV ID: 17
        packet.param3 = (float)cmd.precise_p1();
        if (cmd.content.location.loiter_ccw) {
            packet.param3 *= -1;
        }
        break;

    case MAV_CMD_NAV_LOITER_TURNS:                      // MAV ID: 18
        packet.param1 = cmd.get_loiter_turns();
        packet.param3 = cmd.get_loiter_radius_m();
        if (cmd.content.location.loiter_ccw) {
            packet.param3 = -packet.param3;
        }
        packet.param4 = cmd.content.location.loiter_xtrack; // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
        break;

    case MAV_CMD_NAV_LOITER_TIME:                       // MAV ID: 19
        packet.param1 = cmd.get_loiter_time_s();
        packet.param3 = cmd.content.location.loiter_ccw ? -1.0f : 1.0f;
#if AP_MISSION_EXTENSIONS_ENABLED
        if (cmd.has_extension) {
            packet.param3 = cmd.extension.param3;
        }
#endif
        packet.param4 = cmd.content.location.loiter_xtrack; // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
        break;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:                  // MAV ID: 20
        break;

    case MAV_CMD_NAV_LAND:                              // MAV ID: 21
        packet.param1 = cmd.precise_p1();                        // abort target altitude(m)  (plane only)
        packet.param4 = cmd.content.location.loiter_ccw ? -1 : 1; // yaw direction, (plane deepstall only)
#if AP_MISSION_EXTENSIONS_ENABLED
        if (cmd.type_specific_bits & LAND_ZERO_YAW) {
            packet.param4 = 0;
        }
#endif
        break;

    case MAV_CMD_NAV_TAKEOFF:                           // MAV ID: 22
        packet.param1 = cmd.precise_p1();                         // minimum pitch (plane only)
        break;

    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:           // MAV ID: 30
        packet.param1 = cmd.p1;                         // Climb/Descend
        // 0 = Neutral, cmd complete at +/- 5 of indicated alt.
        // 1 = Climb, cmd complete at or above indicated alt.
        // 2 = Descend, cmd complete at or below indicated alt.
        break;

    case MAV_CMD_NAV_LOITER_TO_ALT:                     // MAV ID: 31
        packet.param2 = cmd.precise_p1();                        // loiter radius(m)
        if (cmd.content.location.loiter_ccw) {
            packet.param2 = -packet.param2;
        }
        packet.param4 = cmd.content.location.loiter_xtrack; // 0 to xtrack from center of waypoint, 1 to xtrack from tangent exit location
        break;

    case MAV_CMD_NAV_ARC_WAYPOINT: {                    // MAV ID: 36
        const float sign = cmd.content.location.loiter_ccw == 0 ? 1.0 : -1.0; // Mavlink command specifies positiive is CW
        packet.param1 = float(cmd.precise_p1()) * sign;
        break;
    }
    case MAV_CMD_NAV_SPLINE_WAYPOINT:                   // MAV ID: 82
        packet.param1 = cmd.precise_p1();                         // delay at waypoint in seconds
        break;

    case MAV_CMD_NAV_GUIDED_ENABLE:                     // MAV ID: 92
        packet.param1 = cmd.p1;                         // on/off. >0.5 means "on", hand-over control to external controller
        break;

    case MAV_CMD_NAV_DELAY:                            // MAV ID: 93
        packet.param1 = cmd.content.nav_delay.seconds; // delay in seconds
        packet.param2 = cmd.content.nav_delay.hour_utc; // absolute time's day of week (utc)
        packet.param3 = cmd.content.nav_delay.min_utc; // absolute time's hour (utc)
        packet.param4 = cmd.content.nav_delay.sec_utc; // absolute time's min (utc)
        break;

#if AP_MISSION_WIDE_CMD_ENABLED
    case MAV_CMD_CONDITION_GATE:
        packet.param2 = cmd.type_specific_bits & 1U;
        break;
#endif  // AP_MISSION_WIDE_CMD_ENABLED

    case MAV_CMD_CONDITION_DELAY:                       // MAV ID: 112
        packet.param1 = cmd.content.delay.seconds;      // delay in seconds
        break;

    case MAV_CMD_CONDITION_DISTANCE:                    // MAV ID: 114
        packet.param1 = cmd.content.distance.meters;    // distance in meters from next waypoint
        break;

    case MAV_CMD_CONDITION_YAW:                         // MAV ID: 115
        packet.param1 = cmd.content.yaw.angle_deg;      // target angle in degrees
        packet.param2 = cmd.content.yaw.turn_rate_dps;  // 0 = use default turn rate otherwise specific turn rate in deg/sec
        packet.param3 = cmd.content.yaw.direction;      // -1 = ccw, +1 = cw
        packet.param4 = cmd.content.yaw.relative_angle; // 0 = absolute angle provided, 1 = relative angle provided
        break;

    case MAV_CMD_DO_JUMP:                               // MAV ID: 177
    case MAV_CMD_DO_JUMP_TAG:                           // MAV ID: 601
        packet.param1 = cmd.content.jump.target;        // jump-to command/tag number
        packet.param2 = cmd.content.jump.num_times;     // repeat count
        break;

    case MAV_CMD_JUMP_TAG:                              // MAV ID: 600
        packet.param1 = cmd.content.jump.target;        // jump-to tag number
        break;

    case MAV_CMD_DO_CHANGE_SPEED:                       // MAV ID: 178
        packet.param1 = cmd.content.speed.speed_type;   // 0 = airspeed, 1 = ground speed
        packet.param2 = cmd.content.speed.target_ms;    // speed in m/s
        packet.param3 = cmd.content.speed.throttle_pct; // throttle as a percentage from 1 ~ 100%
        break;

    case MAV_CMD_DO_SET_HOME:                           // MAV ID: 179
        packet.param1 = cmd.p1;                         // p1=1 means use current location, p1=0 means use provided location
        break;

    case MAV_CMD_DO_SET_RELAY:                          // MAV ID: 181
        packet.param1 = cmd.content.relay.num;          // relay number
        packet.param2 = cmd.content.relay.state;        // 0:off, 1:on
        break;

    case MAV_CMD_DO_REPEAT_RELAY:                       // MAV ID: 182
        packet.param1 = cmd.content.repeat_relay.num;           // relay number
        packet.param2 = cmd.content.repeat_relay.repeat_count;  // count
        packet.param3 = cmd.content.repeat_relay.cycle_time;    // time in seconds
        break;

    case MAV_CMD_DO_SET_SERVO:                          // MAV ID: 183
        packet.param1 = cmd.content.servo.channel;      // channel
        packet.param2 = cmd.content.servo.pwm;          // PWM
        break;

    case MAV_CMD_DO_REPEAT_SERVO:                       // MAV ID: 184
        packet.param1 = cmd.content.repeat_servo.channel;       // channel
        packet.param2 = cmd.content.repeat_servo.pwm;           // PWM
        packet.param3 = cmd.content.repeat_servo.repeat_count;  // count
        packet.param4 = cmd.content.repeat_servo.cycle_time;    // time in milliseconds converted to seconds
        break;

    case MAV_CMD_DO_RETURN_PATH_START:                  // MAV ID: 188
    case MAV_CMD_DO_LAND_START:                         // MAV ID: 189
        break;

    case MAV_CMD_DO_GO_AROUND:                          // MAV ID: 191
        break;

    case MAV_CMD_DO_SET_ROI_LOCATION:                   // MAV ID: 195
    case MAV_CMD_DO_SET_ROI_NONE:                       // MAV ID: 197
        packet.param1 = cmd.p1;                         // gimbal device id
        break;

#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:                            // MAV ID: 201
        packet.param1 = cmd.p1;                         // 0 = no roi, 1 = next waypoint, 2 = waypoint number, 3 = fixed location, 4 = given target (not supported)
        break;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED

    case MAV_CMD_DO_DIGICAM_CONFIGURE:                  // MAV ID: 202
        packet.param1 = cmd.content.digicam_configure.shooting_mode;
        packet.param2 = cmd.content.digicam_configure.shutter_speed;
        packet.param3 = cmd.content.digicam_configure.aperture;
        packet.param4 = cmd.content.digicam_configure.ISO;
        packet.x = cmd.content.digicam_configure.exposure_type;
        packet.y = cmd.content.digicam_configure.cmd_id;
        packet.z = cmd.content.digicam_configure.engine_cutoff_time;
        break;

    case MAV_CMD_DO_DIGICAM_CONTROL:                    // MAV ID: 203
        packet.param1 = cmd.content.digicam_control.session;
        packet.param2 = cmd.content.digicam_control.zoom_pos;
        packet.param3 = cmd.content.digicam_control.zoom_step;
        packet.param4 = cmd.content.digicam_control.focus_lock;
        packet.x = cmd.content.digicam_control.shooting_cmd;
        packet.y = cmd.content.digicam_control.cmd_id;
        break;

#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:                      // MAV ID: 205
        packet.param1 = cmd.content.mount_control.pitch;
        packet.param2 = cmd.content.mount_control.roll;
        packet.param3 = cmd.content.mount_control.yaw;
        packet.z = MAV_MOUNT_MODE_MAVLINK_TARGETING;
        break;
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED

    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:                 // MAV ID: 206
        packet.param1 = cmd.content.cam_trigg_dist.meters;  // distance between camera shots in meters
        packet.param3 = cmd.content.cam_trigg_dist.trigger; // when enabled, camera triggers once immediately
        packet.param4 = cmd.content.cam_trigg_dist.camera_id; // which camera to trigger
        break;

    case MAV_CMD_DO_FENCE_ENABLE:                       // MAV ID: 207
        packet.param1 = cmd.p1;                         // action 0=disable, 1=enable, 2=disable floor, 3=enable except floor
        break;

    case MAV_CMD_DO_PARACHUTE:                          // MAV ID: 208
        packet.param1 = cmd.p1;                         // action 0=disable, 1=enable, 2=release.  See PARACHUTE_ACTION enum
        break;

    case MAV_CMD_DO_SPRAYER:
        packet.param1 = cmd.p1;                         // action 0=disable, 1=enable
        break;

    case MAV_CMD_DO_AUX_FUNCTION:
        packet.param1 = cmd.content.auxfunction.function;
        packet.param2 = cmd.content.auxfunction.switchpos;
        break;

    case MAV_CMD_DO_INVERTED_FLIGHT:                    // MAV ID: 210
        packet.param1 = cmd.p1;                         // normal=0 inverted=1
        break;

#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:                            // MAV ID: 211
        packet.param1 = cmd.content.gripper.num;        // gripper number
        packet.param2 = cmd.content.gripper.action;     // action 0=release, 1=grab.  See GRIPPER_ACTION enum
        break;
#endif

    case MAV_CMD_DO_GUIDED_LIMITS:                      // MAV ID: 222
        packet.param1 = cmd.precise_p1();                         // max time in seconds the external controller will be allowed to control the vehicle
        packet.param2 = cmd.content.guided_limits.alt_min;  // min alt below which the command will be aborted.  0 for no lower alt limit
        packet.param3 = cmd.content.guided_limits.alt_max;  // max alt above which the command will be aborted.  0 for no upper alt limit
        packet.param4 = cmd.content.guided_limits.horiz_max;// max horizontal distance the vehicle can move before the command will be aborted.  0 for no horizontal limit
        break;

    case MAV_CMD_DO_AUTOTUNE_ENABLE:
        packet.param1 = cmd.p1;                         // disable=0 enable=1
        break;

    case MAV_CMD_DO_SET_REVERSE:
        packet.param1 = cmd.p1;   // 0 = forward, 1 = reverse
        break;

    case MAV_CMD_NAV_ALTITUDE_WAIT:                     // MAV ID: 83
        packet.param1 = cmd.content.altitude_wait.altitude;
        packet.param2 = cmd.content.altitude_wait.descent_rate;
        packet.param3 = cmd.precise_scalar(cmd.content.altitude_wait.wiggle_time);
        break;

    case MAV_CMD_NAV_VTOL_TAKEOFF:
        break;

    case MAV_CMD_NAV_VTOL_LAND:
        packet.param1 = cmd.p1;
        break;

    case MAV_CMD_DO_VTOL_TRANSITION:
        packet.param1 = cmd.content.do_vtol_transition.target_state;
        break;

    case MAV_CMD_DO_ENGINE_CONTROL:
        packet.param1 = cmd.content.do_engine_control.start_control?1:0;
        packet.param2 = cmd.content.do_engine_control.cold_start?1:0;
        packet.param3 = cmd.precise_scalar(cmd.content.do_engine_control.height_delay_cm * 0.01f);
        if (cmd.content.do_engine_control.allow_disarmed_start) {
            packet.param4 = ENGINE_CONTROL_OPTIONS_ALLOW_START_WHILE_DISARMED;
        }
        break;

#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        packet.param1 = cmd.payload_descent_m();
        break;
#endif

    case MAV_CMD_NAV_SET_YAW_SPEED:
        packet.param1 = cmd.content.set_yaw_speed.angle_deg;        // target angle in degrees
        packet.param2 = cmd.content.set_yaw_speed.speed;            // speed in meters/second
        packet.param3 = cmd.content.set_yaw_speed.relative_angle;   // 0 = absolute angle, 1 = relative angle
        break;

    case MAV_CMD_DO_WINCH:
        packet.param1 = cmd.content.winch.num;              // winch number
        packet.param2 = cmd.content.winch.action;           // action (0 = relax, 1 = length control, 2 = rate control).  See WINCH_ACTION enum
        packet.param3 = cmd.content.winch.release_length;   // cable distance to unwind in meters, negative numbers to wind in cable
        packet.param4 = cmd.content.winch.release_rate;     // release rate in meters/second
        break;

    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
        packet.param1 = cmd.precise_p1(); // Resume repeat distance (m)
        break;

    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
        packet.param1 = cmd.p1;
        packet.param2 = cmd.content.scripting.p1;
        packet.param3 = cmd.content.scripting.p2;
        packet.param4 = cmd.content.scripting.p3;
        break;

#if AP_EXTERNAL_BINDING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        packet.param1 = cmd.content.nav_script_time.command;
        packet.param2 = cmd.content.nav_script_time.timeout_s;
        packet.param3 = cmd.content.nav_script_time.arg1.get();
        packet.param4 = cmd.content.nav_script_time.arg2.get();
        packet.x = cmd.content.nav_script_time.arg3;
        packet.y = cmd.content.nav_script_time.arg4;
        break;
#endif

    case MAV_CMD_NAV_ATTITUDE_TIME:
        packet.param1 = cmd.content.nav_attitude_time.time_sec;
        packet.param2 = cmd.content.nav_attitude_time.roll_deg;
        packet.param3 = cmd.content.nav_attitude_time.pitch_deg;
        packet.param4 = cmd.content.nav_attitude_time.yaw_deg;
        packet.x = cmd.content.nav_attitude_time.climb_rate;
        break;

    case MAV_CMD_DO_PAUSE_CONTINUE:
        packet.param1 = cmd.p1;
        break;

    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
        packet.param1 = cmd.content.gimbal_manager_pitchyaw.pitch_angle_deg;
        packet.param2 = cmd.content.gimbal_manager_pitchyaw.yaw_angle_deg;
        packet.param3 = cmd.content.gimbal_manager_pitchyaw.pitch_rate_degs;
        packet.param4 = cmd.content.gimbal_manager_pitchyaw.yaw_rate_degs;
        packet.x = cmd.content.gimbal_manager_pitchyaw.flags;
        packet.z = cmd.content.gimbal_manager_pitchyaw.gimbal_id;
        break;

    case MAV_CMD_IMAGE_START_CAPTURE:
        packet.param1 = cmd.content.image_start_capture.instance;
        packet.param2 = cmd.content.image_start_capture.interval_s;
        packet.param3 = cmd.content.image_start_capture.total_num_images;
        packet.param4 = cmd.content.image_start_capture.start_seq_number;
        break;

    case MAV_CMD_IMAGE_STOP_CAPTURE:
        packet.param1 = cmd.p1;
        break;

    case MAV_CMD_SET_CAMERA_ZOOM:
        packet.param1 = cmd.content.set_camera_zoom.zoom_type;
        packet.param2 = cmd.content.set_camera_zoom.zoom_value;
        packet.param3 = cmd.content.set_camera_zoom.camera_id;
        break;

    case MAV_CMD_SET_CAMERA_FOCUS:
        packet.param1 = cmd.content.set_camera_focus.focus_type;
        packet.param2 = cmd.content.set_camera_focus.focus_value;
        packet.param3 = cmd.content.set_camera_focus.camera_id;
        break;

    case MAV_CMD_SET_CAMERA_SOURCE:
        packet.param1 = cmd.content.set_camera_source.instance;
        packet.param2 = cmd.content.set_camera_source.primary_source;
        packet.param3 = cmd.content.set_camera_source.secondary_source;
        break;

    case MAV_CMD_VIDEO_START_CAPTURE:
        packet.param1 = cmd.content.video_start_capture.video_stream_id;
        packet.param2 = cmd.content.video_start_capture.status_frequency;
        packet.param3 = cmd.content.video_start_capture.camera_id;
        break;

    case MAV_CMD_VIDEO_STOP_CAPTURE:
        packet.param1 = cmd.content.video_stop_capture.video_stream_id;
        packet.param2 = cmd.content.video_stop_capture.camera_id;
        break;

#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
        packet.param1 = cmd.content.wpnext_offset.gimbal_id;
        packet.y = cmd.content.wpnext_offset.roll_offset_cd * 0.01;
        packet.x = cmd.content.wpnext_offset.pitch_offset_cd * 0.01;
        packet.z = cmd.precise_scalar(cmd.content.wpnext_offset.yaw_offset_cd * 0.01);
        break;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

    default:
        // unrecognised command
        return false;
    }

#if AP_MISSION_EXTENSIONS_ENABLED
    if (cmd.has_extension) {
        const auto &ext = cmd.extension;
        switch (cmd.id) {
        case MAV_CMD_NAV_TAKEOFF:
        case MAV_CMD_NAV_LAND:
            if (!is_zero(ext.param3)) {
                if (cmd.id == MAV_CMD_NAV_LAND) {
                    packet.param2 = ext.param2;
                } else {
                    packet.param3 = ext.param2;
                }
                packet.param4 = ext.param4;
            }
            break;
        case MAV_CMD_NAV_LOITER_UNLIM:
            packet.param4 = ext.param3;
            break;
        case MAV_CMD_NAV_LOITER_TO_ALT:
            packet.param1 = ext.param3;
            break;
        case MAV_CMD_NAV_VTOL_TAKEOFF:
            packet.param2 = ext.param1;
            packet.param4 = ext.param3;
            break;
        case MAV_CMD_NAV_VTOL_LAND:
            packet.param3 = ext.param1;
            packet.param4 = ext.param3;
            break;
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        case MAV_CMD_DO_SET_ROI:
            packet.param2 = ext.param1;
            packet.param3 = ext.param3;
            break;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
        case MAV_CMD_DO_GO_AROUND:
        case MAV_CMD_DO_SET_ROI_LOCATION:
        case MAV_CMD_DO_SET_ROI_NONE:
            packet.param1 = ext.param1;
            break;
        case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
            packet.param2 = ext.param1;
            if (isnan(ext.param3)) {
                packet.param4 = NAN;
            }
            break;
        case MAV_CMD_DO_FENCE_ENABLE:
        case MAV_CMD_DO_AUTOTUNE_ENABLE:
        case MAV_CMD_DO_VTOL_TRANSITION:
        case MAV_CMD_VIDEO_STOP_CAPTURE:
            packet.param2 = ext.param1;
            break;
        case MAV_CMD_SET_CAMERA_ZOOM:
        case MAV_CMD_SET_CAMERA_FOCUS:
        case MAV_CMD_VIDEO_START_CAPTURE:
            packet.param3 = ext.param1;
            break;
        case MAV_CMD_DO_DIGICAM_CONTROL:
            packet.z = ext.param1;
            break;
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        case MAV_CMD_DO_MOUNT_CONTROL:
            packet.param4 = ext.param1;
            packet.z = ext.param3;
            memcpy(&packet.x, &ext.param2, sizeof(packet.x));
            memcpy(&packet.y, &ext.param4, sizeof(packet.y));
            break;
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
        }
    }
    if (cmd.has_extension && (cmd.id == MAV_CMD_NAV_SCRIPT_TIME || cmd.id == MAV_CMD_NAV_ATTITUDE_TIME ||
                              cmd.id == MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW)) {
        packet.param1 = cmd.extension.param1;
        packet.param2 = cmd.extension.param2;
        packet.param3 = cmd.extension.param3;
        packet.param4 = cmd.extension.param4;
    }
#endif
    // copy location from mavlink to command
    if (stored_in_location(cmd.id)) {
#if AP_MISSION_EXTENSIONS_ENABLED
        const uint8_t defaults = cmd.type_specific_bits & location_default_mask(cmd.id);
        if (defaults & DEFAULT_PARAM2) {
            packet.param2 = NAN;
        }
        if (defaults & DEFAULT_PARAM3) {
            packet.param3 = NAN;
        }
        if (defaults & DEFAULT_PARAM4) {
            packet.param4 = NAN;
        }
#endif
        packet.x = cmd.content.location.lat;
        packet.y = cmd.content.location.lng;

        packet.z = cmd.content.location.alt * 0.01f;   // cmd alt in cm to m
        if (cmd.content.location.relative_alt) {
            packet.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        } else {
            packet.frame = MAV_FRAME_GLOBAL;
        }
#if AP_TERRAIN_AVAILABLE
        if (cmd.content.location.terrain_alt) {
            // this is a above-terrain altitude
            if (!cmd.content.location.relative_alt) {
                // refuse to return non-relative terrain mission
                // items. Internally we do have these, and they
                // have home.alt added, but we should never be
                // returning them to the GCS, as the GCS doesn't know
                // our home.alt, so it would have no way to properly
                // interpret it
                return false;
            }
            packet.frame = MAV_FRAME_GLOBAL_TERRAIN_ALT;
        }
#else
        // don't ever return terrain mission items if no terrain support
        if (cmd.content.location.terrain_alt) {
            return false;
        }
#endif
    }

    // if we got this far then it must have been successful
    return true;
}

///
/// private methods
///

/// complete - mission is marked complete and clean-up performed including calling the mission_complete_fn
void AP_Mission::complete()
{
    // flag mission as complete
    _flags.state = MISSION_COMPLETE;
    _flags.in_landing_sequence = false;
    _flags.in_return_path = false;

    // callback to main program's mission complete function
    _mission_complete_fn();
}

/// advance_current_nav_cmd - moves current nav command forward
///     do command will also be loaded
///     accounts for do-jump commands
//      returns true if command is advanced, false if failed (i.e. mission completed)
bool AP_Mission::advance_current_nav_cmd(uint16_t starting_index)
{
    // exit immediately if we're not running
    if (_flags.state != MISSION_RUNNING) {
        return false;
    }

    // exit immediately if current nav command has not completed
    if (_flags.nav_cmd_loaded) {
        return false;
    }

    // stop the current running do command
    _do_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    _flags.do_cmd_loaded = false;
    _flags.do_cmd_all_done = false;

    // get starting point for search
    uint16_t cmd_index = starting_index > 0 ? starting_index - 1 : _nav_cmd.index;
    if (cmd_index == AP_MISSION_CMD_INDEX_NONE) {
        // start from beginning of the mission command list
        cmd_index = AP_MISSION_FIRST_REAL_COMMAND;
    } else {
        // start from one position past the current nav command
        cmd_index++;
    }

    // the next nav command follows on from the previous one unless it was chosen from outside the sequence.
    // A command the vehicle skips does not run so the commands after it are judged the same way
    const bool follows_prev = (starting_index == 0) && (_nav_cmd.index != AP_MISSION_CMD_INDEX_NONE);

    // avoid endless loops
    uint8_t max_loops = 255;

    // search until we find next nav command or reach end of command list
    while (!_flags.nav_cmd_loaded) {
        if (max_loops-- == 0) {
            // infinite loop.  This can happen if there's a loop involving
            // only nav commands (no DO commands) which won't start()
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: no nav command found, giving up");
            return false;
        }

        // get next command
        Mission_Command cmd;
        if (!get_next_cmd(cmd_index, cmd, _jump_tracking)) {
            return false;
        }

        // check if navigation or "do" command
        if (is_nav_cmd(cmd)) {
            _flags.nav_cmd_follows_prev = follows_prev;
            // save previous nav command index
            _prev_nav_cmd_id = _nav_cmd.id;
            _prev_nav_cmd_index = _nav_cmd.index;
            // save separate previous nav command index if it contains lat,long,alt
            if (!(cmd.content.location.lat == 0 && cmd.content.location.lng == 0)) {
                _prev_nav_cmd_wp_index = _nav_cmd.index;
            }
            // set current navigation command and start it
            _nav_cmd = cmd;
            _flags.rejoining_return_path = false;
            if (start_command(_nav_cmd)) {
                _flags.nav_cmd_loaded = true;
                if (_jump_tag.age > 0 && _jump_tag.age < UINT16_MAX) {
                    // we're tracking a tag so increase it's age on every new NAV item
                    _jump_tag.age++;
                }
            }
            // save a loaded wp index in history array for when _repeat_dist is set via MAV_CMD_DO_SET_RESUME_REPEAT_DIST
            // and prevent history being re-written until vehicle returns to interrupted position
            if (_repeat_dist > 0 && !_flags.resuming_mission && _nav_cmd.index != AP_MISSION_CMD_INDEX_NONE && !(_nav_cmd.content.location.lat == 0 && _nav_cmd.content.location.lng == 0)) {
                // update mission history. last index position is always the most recent wp loaded.
                for (uint8_t i=0; i<AP_MISSION_MAX_WP_HISTORY-1; i++) {
                    _wp_index_history[i] = _wp_index_history[i+1];
                }
                _wp_index_history[AP_MISSION_MAX_WP_HISTORY-1] = _nav_cmd.index;
            }
            // check if the vehicle is resuming and has returned to where it was interrupted
            if (_flags.resuming_mission && _nav_cmd.index == _wp_index_history[AP_MISSION_MAX_WP_HISTORY-1]) {
                // vehicle has resumed previous position
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: Returned to interrupted WP");
                _flags.resuming_mission = false;
            }

        } else {
            // set current do command and start it (if not already set)
            if (!_flags.do_cmd_loaded) {
                _do_cmd = cmd;
                _flags.do_cmd_loaded = true;
                start_command(_do_cmd);
            }
        }
    }

    // if we have not found a do command then set flag to show there are no do-commands to be run before nav command completes
    if (!_flags.do_cmd_loaded) {
        _flags.do_cmd_all_done = true;
    }

    // if we got this far we must have successfully advanced the nav command
    return true;
}

/// advance_current_do_cmd - moves current do command forward
///     accounts for do-jump commands
void AP_Mission::advance_current_do_cmd()
{
    // exit immediately if we're not running or we've completed all possible "do" commands
    if (_flags.state != MISSION_RUNNING || _flags.do_cmd_all_done) {
        return;
    }

    // get starting point for search
    uint16_t cmd_index = _do_cmd.index;
    if (cmd_index == AP_MISSION_CMD_INDEX_NONE) {
        cmd_index = AP_MISSION_FIRST_REAL_COMMAND;
    } else {
        // start from one position past the current do command
        cmd_index = _do_cmd.index + 1;
    }

    // find next do command
    Mission_Command cmd;
    if (!get_next_do_cmd(cmd_index, cmd)) {
        // set flag to stop unnecessarily searching for do commands
        _flags.do_cmd_all_done = true;
        return;
    }

    // set current do command and start it
    _do_cmd = cmd;
    _flags.do_cmd_loaded = true;
    start_command(_do_cmd);
}

/// get_next_cmd - gets next command found at or after scan_index
///     returns true if found, false if not found (i.e. mission complete)
///     accounts for do_jump commands
///     scan_index is the caller's position in the mission, and is advanced by this function: on
///     success it is left pointing at the command to resume the scan from, which is the index
///     after the one returned, not after the index the scan was asked to start at.  Following a
///     jump moves the scan elsewhere in the mission, so a caller that steps its own index instead
///     would silently discard the jump.  Its value is unspecified on failure
bool AP_Mission::get_next_cmd(uint16_t &scan_index, Mission_Command& cmd, jump_tracking_array_t &jump_state)
{
    Mission_Command temp_cmd;

    // search until the end of the mission command list
    uint8_t max_loops = 64;
    while (scan_index < (unsigned)_cmd_total) {
        // load the next command
        if (!read_cmd_from_storage(scan_index, temp_cmd)) {
            // this should never happen because of check above but just in case
            return false;
        }

        // check for do-jump-tag command and convert target tag to do-jump target index and do-jump to it
        if (temp_cmd.id == MAV_CMD_DO_JUMP_TAG) {
            // convert tmp_cmd target from a target tag to a target index
            temp_cmd.content.jump.target = get_index_of_jump_tag(temp_cmd.content.jump.target);
            temp_cmd.id = MAV_CMD_DO_JUMP;
        }

        // check for do-jump command
        if (temp_cmd.id == MAV_CMD_DO_JUMP) {

            if (max_loops-- == 0) {
                return false;
            }

            // check for invalid target
            if ((temp_cmd.content.jump.target >= (unsigned)_cmd_total) || (temp_cmd.content.jump.target == 0)) {
                // To-Do: log an error?
                return false;
            }

            // get number of times jump command has already been run
            if (temp_cmd.content.jump.num_times == AP_MISSION_JUMP_REPEAT_FOREVER ||
                get_jump_times_run(temp_cmd, jump_state) < temp_cmd.content.jump.num_times) {
                // update the record of the number of times run
                if (!_flags.resuming_mission) {
                    increment_jump_times_run(temp_cmd, jump_state);
                }
                // continue searching from jump target
                scan_index = temp_cmd.content.jump.target;
            } else {
                if (!option_is_set(Option::DONT_ZERO_COUNTER)) {
                    /*
                      when we have completed a jump loop reset the counter
                      so if the user changes WP back to restart the loop
                      they get the count again
                    */
                    for (uint8_t i=0; i<AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS; i++) {
                        if (jump_state[i].index == scan_index) {
                            jump_state[i].num_times_run = 0;
                            break;
                        }
                    }
                }
                // jump has been run specified number of times so move search to next command in mission
                scan_index++;
            }
        } else {
            // this is a non-jump command so return it, leaving the scan positioned after it
            cmd = temp_cmd;
            scan_index = temp_cmd.index + 1;
            return true;
        }
    }

    // if we got this far we did not find a navigation command
    return false;
}

/// get_next_do_cmd - gets next "do" or "conditional" command after start_index
///     returns true if found, false if not found
///     stops and returns false if it hits another navigation command before it finds the first do or conditional command
///     accounts for do_jump commands, following them on a private copy of the jump counters so the running
///     mission's num_times_run is never changed (advance_current_nav_cmd is responsible for that)
bool AP_Mission::get_next_do_cmd(uint16_t start_index, Mission_Command& cmd)
{
    Mission_Command temp_cmd;

    // check we have not passed the end of the mission list
    if (start_index >= (unsigned)_cmd_total) {
        return false;
    }

    // look ahead on a private copy of the jump tracking so the running mission's jump counters are untouched
    jump_tracking_array_t jump_state;
    memcpy(jump_state, _jump_tracking, sizeof(jump_state));

    // get next command; the scan position is discarded, only the single command is wanted
    uint16_t scan_index = start_index;
    if (!get_next_cmd(scan_index, temp_cmd, jump_state)) {
        // no more commands so return failure
        return false;
    } else if (is_nav_cmd(temp_cmd)) {
        // if it's a "navigation" command then return false because we do not progress past nav commands
        return false;
    } else {
        // this must be a "do" or "conditional" and is not a do-jump command so return it
        cmd = temp_cmd;
        return true;
    }
}

///
/// jump handling methods
///

// Set the mission index to the first JUMP_TAG with this tag.
// Returns true on success, else false if no appropriate JUMP_TAG match can be found or if setting the index failed
bool AP_Mission::jump_to_tag(const uint16_t tag)
{
    const uint16_t index = get_index_of_jump_tag(tag);
    if (index == 0) {
        return false;
    }
    return set_current_cmd(index);
}

// find the first JUMP_TAG with this tag and return its index.
// Returns 0 if no appropriate JUMP_TAG match can be found.
uint16_t AP_Mission::get_index_of_jump_tag(const uint16_t tag) const
{
    const auto count = num_commands();
    for (uint16_t i = 1; i < count; i++) {
        if (get_command_id(i) != uint16_t(MAV_CMD_JUMP_TAG)) {
            continue;
        }
        Mission_Command tmp;
        if (!read_cmd_from_storage(i, tmp)) {
            continue;
        }
        if (tmp.id == MAV_CMD_JUMP_TAG && tmp.content.jump.target == tag) {
            return i;
        }
    }
    return 0;
}

#if AP_EXTERNAL_BINDING_ENABLED
bool AP_Mission::get_last_jump_tag(uint16_t &tag, uint16_t &age) const
{
    if (_jump_tag.age == 0) {
        return false;
    }
    tag = _jump_tag.tag;
    age = _jump_tag.age;
    return true;
}
#endif

// init_jump_tracking - initialise jump_tracking variables
void AP_Mission::init_jump_tracking()
{
    for (uint8_t i=0; i<AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS; i++) {
        _jump_tracking[i].index = AP_MISSION_CMD_INDEX_NONE;
        _jump_tracking[i].num_times_run = 0;
    }
}

/// get_jump_times_run - returns number of times the jump command has been run
int16_t AP_Mission::get_jump_times_run(const Mission_Command& cmd, jump_tracking_array_t &jump_state)
{
    // exit immediately if cmd is not a do-jump command or target is invalid
    if ((cmd.id != MAV_CMD_DO_JUMP) || (cmd.content.jump.target >= (unsigned)_cmd_total) || (cmd.content.jump.target == 0)) {
        // To-Do: log an error?
        return AP_MISSION_JUMP_TIMES_MAX;
    }

    // search through jump_tracking array for this cmd
    for (uint8_t i=0; i<AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS; i++) {
        if (jump_state[i].index == cmd.index) {
            return jump_state[i].num_times_run;
        } else if (jump_state[i].index == AP_MISSION_CMD_INDEX_NONE) {
            // we've searched through all known jump commands and haven't found it so allocate new space in jump_state array
            jump_state[i].index = cmd.index;
            jump_state[i].num_times_run = 0;
            return 0;
        }
    }

    // if we've gotten this far then the _jump_tracking array must be full
    // To-Do: log an error?
    return AP_MISSION_JUMP_TIMES_MAX;
}

/// increment_jump_times_run - increments the recorded number of times the jump command has been run
void AP_Mission::increment_jump_times_run(Mission_Command& cmd, jump_tracking_array_t &jump_state)
{
    // only the running mission takes the jumps recorded in the live counters, so only those are
    // worth telling the GCS about; a look-ahead on a private cursor stays quiet
    const bool send_gcs_msg = (&jump_state == &_jump_tracking);

    // exit immediately if cmd is not a do-jump command
    if (cmd.id != MAV_CMD_DO_JUMP) {
        // To-Do: log an error?
        return;
    }

    // search through jump_tracking array for this cmd
    for (uint8_t i=0; i<AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS; i++) {
        if (jump_state[i].index == cmd.index) {
            jump_state[i].num_times_run++;
            if (send_gcs_msg) {
                if (cmd.content.jump.num_times == AP_MISSION_JUMP_REPEAT_FOREVER) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: %u Jump %i/unlimited", jump_state[i].index, jump_state[i].num_times_run);
                } else {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission: %u Jump %i/%i", jump_state[i].index, jump_state[i].num_times_run, cmd.content.jump.num_times);
                }
            }
            return;
        } else if (jump_state[i].index == AP_MISSION_CMD_INDEX_NONE) {
            // we've searched through all known jump commands and haven't found it so allocate new space in jump_state array
            jump_state[i].index = cmd.index;
            jump_state[i].num_times_run = 1;
            return;
        }
    }

    // if we've gotten this far then the _jump_tracking array must be full
    // To-Do: log an error
    return;
}

// an explicit clear replaces a format this firmware does not know
bool AP_Mission::reinitialise_storage()
{
    WITH_SEMAPHORE(_rsem);
    // the extensions belong to records of the old format
    if (!_storage.erase_extensions() || !_storage.set_version(AP_MISSION_EEPROM_VERSION)) {
        return false;
    }
    _unknown_format = false;
#if AP_SDCARD_STORAGE_ENABLED
    _failed_sdcard_storage = false;
#endif
    _commands_max = _storage.capacity();
    _cmd_total.set_and_save(0);
#if AP_MISSION_INDEX_ENABLED
    _index.reset();
#endif // AP_MISSION_INDEX_ENABLED
    _last_change_time_ms = AP_HAL::millis();
    return true;
}

bool AP_Mission::check_eeprom_version()
{
    uint32_t version;
    if (!_storage.read_version(version)) {
        return false;
    }
    if (AP_Mission_Storage::committed(version, AP_MISSION_WIDE_CMD_ENABLED)) {
        return true;
    }
    // Only initialise erased storage. A different format may belong to
    // newer firmware and must survive a downgrade.
    if (version != 0 && version != UINT32_MAX) {
        _unknown_format = true;
        return false;
    }
    return clear() && _storage.set_version(AP_MISSION_EEPROM_VERSION);
}

// find the nearest landing sequence starting point (DO_LAND_START) and
// return its index.  Returns 0 if no appropriate DO_LAND_START point can
// be found.
uint16_t AP_Mission::get_landing_sequence_start(const Location &current_loc)
{
    uint16_t landing_start_index = 0;
    float min_distance = -1;

    // the indexed positions, unless there are too many to list
    const AP_Mission_Index::List *listed = nullptr;
#if AP_MISSION_INDEX_ENABLED
    // scan while the index is still being built for a new mission
    AP_Mission_Index::List indexed_list;
    {
        WITH_SEMAPHORE(_rsem);
        if (!index_pending() && !_index.land_starts().overflow) {
            indexed_list = _index.land_starts();
            listed = &indexed_list;
        }
    }
#endif // AP_MISSION_INDEX_ENABLED

    // Go through the landing start commands looking for the nearest,
    // scanning the mission when the index cannot list them all
    const uint16_t count = listed != nullptr ? listed->count : num_commands();
    for (uint16_t n = listed != nullptr ? 0 : 1; n < count; n++) {
        const uint16_t i = listed != nullptr ? listed->item[n] : n;
        if (listed == nullptr && get_command_id(i) != uint16_t(MAV_CMD_DO_LAND_START)) {
            continue;
        }
        Mission_Command tmp;
        if (!read_cmd_from_storage(i, tmp)) {
            continue;
        }
        if (tmp.id == MAV_CMD_DO_LAND_START) {
            if (!tmp.content.location.initialised() && !get_next_nav_cmd(i, tmp)) {
                // command does not have a valid location and cannot get next valid
                continue;
            }

            const float tmp_distance = tmp.content.location.get_distance_NED_alt_frame(current_loc).length();
            if (min_distance < 0 || tmp_distance < min_distance) {
                min_distance = tmp_distance;
                landing_start_index = i;
            }
        }
    }

    return landing_start_index;
}

/*
   find the nearest landing sequence starting point (DO_LAND_START) and
   switch to that mission item.  Returns false if no DO_LAND_START
   available.
 */
bool AP_Mission::jump_to_landing_sequence(const Location &current_loc)
{
    uint16_t land_idx = get_landing_sequence_start(current_loc);
    if (land_idx != 0 && set_current_cmd(land_idx)) {

        //if the mission has ended it has to be restarted
        if (state() == AP_Mission::MISSION_STOPPED) {
            resume();
        }

        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Landing sequence start");
        return true;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Unable to start landing sequence");
    return false;
}

/*
   join the mission at the closest point after a DO_RETURN_PATH_START and before DO_LAND_START or landing
   if that point is part way along a leg the vehicle flies to it and then follows the leg
 */
bool AP_Mission::jump_to_closest_mission_leg(const Location &current_loc)
{
    if (_flags.state == MISSION_RUNNING) {
        // if mission is already running don't switch away from a active landing or return path
        if (_flags.in_landing_sequence) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Landing sequence active");
            return true;

        } else if (_flags.in_return_path) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Return path active");
            return true;
        }
    }

    uint16_t landing_start_index = 0;
    uint16_t rejoin_leg_start_index = AP_MISSION_CMD_INDEX_NONE;
    Location rejoin_loc;
    float min_distance = -1;

    // This defines the maximum number of waypoints that will be searched, this limits the worst case runtime
    uint16_t search_remaining = 1000;

    // the indexed positions, unless there are too many to list
    const AP_Mission_Index::List *listed = nullptr;
#if AP_MISSION_INDEX_ENABLED
    // scan while the index is still being built for a new mission
    AP_Mission_Index::List indexed_list;
    {
        WITH_SEMAPHORE(_rsem);
        if (!index_pending() && !_index.return_paths().overflow) {
            indexed_list = _index.return_paths();
            listed = &indexed_list;
        }
    }
#endif // AP_MISSION_INDEX_ENABLED

    // Go through each DO_RETURN_PATH_START, scanning the mission when the
    // index cannot list them all
    const uint16_t count = listed != nullptr ? listed->count : num_commands();
    for (uint16_t n = listed != nullptr ? 0 : 1; n < count; n++) {
        const uint16_t i = listed != nullptr ? listed->item[n] : n;
        // the mission can change after the list was copied
        if (get_command_id(i) != uint16_t(MAV_CMD_DO_RETURN_PATH_START)) {
            continue;
        }
        uint16_t tmp_index;
        uint16_t tmp_leg_start_index;
        Location tmp_rejoin_loc;
        float tmp_distance;
        if (distance_to_mission_leg(i, search_remaining, tmp_distance, tmp_index, tmp_leg_start_index, tmp_rejoin_loc, current_loc) && (min_distance < 0 || tmp_distance <= min_distance)){
            min_distance = tmp_distance;
            landing_start_index = tmp_index;
            rejoin_leg_start_index = tmp_leg_start_index;
            rejoin_loc = tmp_rejoin_loc;
        }
        if (search_remaining == 0) {
            // Run out of time to search, stop and return the best so far
            break;
        }
    }

    if (landing_start_index == 0) {
        // failed to find a return path leg
        return false;
    }

    if (rejoin_leg_start_index != AP_MISSION_CMD_INDEX_NONE) {
        // the closest point is part way along a leg
        if (!start_return_path_rejoin(rejoin_leg_start_index, landing_start_index, rejoin_loc)) {
            return false;
        }
    } else if (!set_current_cmd(landing_start_index)) {
        return false;
    }

    // if the mission has ended it has to be restarted
    if (state() == AP_Mission::MISSION_STOPPED) {
        resume();
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Return path started");
    _flags.in_return_path = true;
    return true;
}

// start the mission from a virtual wp at rejoin_loc on the leg from leg_start_index to leg_end_index
// the leg's own wps and do commands then follow as normal
bool AP_Mission::start_return_path_rejoin(uint16_t leg_start_index, uint16_t leg_end_index, const Location &rejoin_loc)
{
    // a stopped mission only loads the leg start in set_current_cmd, it does not start it
    if (_flags.state == MISSION_RUNNING) {
        stop();
    }
    if (!set_current_cmd(leg_start_index)) {
        return false;
    }
    _rejoin.leg_end_index = leg_end_index;
    _rejoin.change_time_ms = _last_change_time_ms;

    // replace the leg start with a plain wp at the rejoin point, the
    // index is kept so the mission continues with the rest of the leg
    _rejoin.cmd = {};
    _rejoin.cmd.index = leg_start_index;
    _rejoin.cmd.id = MAV_CMD_NAV_WAYPOINT;
    _rejoin.cmd.content.location = rejoin_loc;
    _nav_cmd = _rejoin.cmd;
    _flags.rejoining_return_path = true;

    resume();
    return true;
}

// jumps the mission to the closest landing abort that is planned, returns false if unable to find a valid abort
bool AP_Mission::jump_to_abort_landing_sequence(const Location &current_loc)
{
    uint16_t abort_index = 0;
    float min_distance = FLT_MAX;

    const auto count = num_commands();
    for (uint16_t i = 1; i < count; i++) {
        if (get_command_id(i) != uint16_t(MAV_CMD_DO_GO_AROUND)) {
            continue;
        }
        Mission_Command tmp;
        if (!read_cmd_from_storage(i, tmp)) {
            continue;
        }
        if (tmp.id == MAV_CMD_DO_GO_AROUND) {
            float tmp_distance = tmp.content.location.get_distance(current_loc);
            if (tmp_distance < min_distance) {
                min_distance = tmp_distance;
                abort_index = i;
            }
        }
    }

    if (abort_index != 0 && set_current_cmd(abort_index)) {

        //if the mission has ended it has to be restarted
        if (state() == AP_Mission::MISSION_STOPPED) {
            resume();
        }

        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Landing abort sequence start");
        return true;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Unable to start find a landing abort sequence");
    return false;
}

// check which is the shortest route to landing an RTL via a DO_LAND_START or continuing on the current mission plan
bool AP_Mission::is_best_land_sequence(const Location &current_loc)
{
    // check if there is even a running mission to interupt
    if (_flags.state != MISSION_RUNNING) {
        return false;
    }

    // check if aircraft has already jumped to a landing sequence
    if (_flags.in_landing_sequence) {
        return true;
    }

    // check if MIS_OPTIONS bit set to allow distance calculation to be done
    if (!option_is_set(Option::FAILSAFE_TO_BEST_LANDING)) {
        return false;
    }

    // The decision to allow a failsafe to interupt a potential landing approach
    // is a distance travelled minimization problem.  Look forward in
    // mission to evaluate the shortest remaining distance to land.

    // go through the mission for the nearest DO_LAND_START first as this is the most probable route
    // to a landing with the minimum number of WP.
    uint16_t do_land_start_index = get_landing_sequence_start(current_loc);
    if (do_land_start_index == 0) {
        // then no DO_LAND_START commands are in mission and normal failsafe behaviour should be maintained
        return false;
    }

    // get distance to landing if travelled to nearest DO_LAND_START via RTL
    float dist_via_do_land;
    if (!distance_to_landing(do_land_start_index, dist_via_do_land, current_loc)) {
        // cant get a valid distance to landing
        return false;
    }

    // get distance to landing if continue along current mission path
    float dist_continue_to_land;
    if (!distance_to_landing(_nav_cmd.index, dist_continue_to_land, current_loc)) {
        // cant get a valid distance to landing
        return false;
    }

    // compare distances
    if (dist_via_do_land >= dist_continue_to_land) {
        // then the mission should carry on uninterrupted as that is the shorter distance
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Rejecting RTL: closer land if mis continued");
        return true;
    } else {
        // allow failsafes to interrupt the current mission
        return false;
    }
}

// Approximate the distance travelled to get to a landing.  DO_JUMP commands are observed in look forward.
bool AP_Mission::distance_to_landing(uint16_t index, float &tot_distance, Location prev_loc)
{
    Mission_Command temp_cmd;
    tot_distance = 0.0f;

    // look ahead on a private copy of the jump tracking so the running mission's jump counters are untouched
    jump_tracking_array_t jump_state;
    memcpy(jump_state, _jump_tracking, sizeof(jump_state));

    // run through remainder of mission to approximate a distance to landing
    for (uint8_t i=0; i<UINT8_MAX; i++) {
        // search for the next command that contributes to the distance, stepping over the
        // do-commands in between.  get_next_cmd advances index, so jumps taken on the way are kept
        bool found = false;
        for (uint8_t j=0; j<UINT8_MAX && index < (unsigned)_cmd_total; j++) {
            // get next command
            if (!get_next_cmd(index, temp_cmd, jump_state)) {
                // reached the end of the mission without finding a landing
                return false;
            }
            if (temp_cmd.id == MAV_CMD_NAV_WAYPOINT || temp_cmd.id == MAV_CMD_NAV_SPLINE_WAYPOINT || is_landing_type_cmd(temp_cmd.id)) {
                found = true;
                break;
            } else if (is_nav_cmd(temp_cmd) || temp_cmd.id == MAV_CMD_CONDITION_DELAY) {
                // if we receive a nav command that we dont handle then give up as cant measure the distance e.g. MAV_CMD_NAV_LOITER_UNLIM
                return false;
            }
        }
        if (!found) {
            // ran out of mission, or out of look-ahead, without reaching a command we can measure to
            return false;
        }

        if (!(temp_cmd.content.location.lat == 0 && temp_cmd.content.location.lng == 0)) {
            // add distance to running total
            float disttemp = prev_loc.get_distance(temp_cmd.content.location);
            tot_distance = tot_distance + disttemp;

            // store wp location as previous
            prev_loc = temp_cmd.content.location;
        }

        if (is_landing_type_cmd(temp_cmd.id)) {
            // reached a landing!
            return true;
        }
    }

    return false;
}

// calculate the point the given proportion along the leg from start to end
// returns false if the leg is not straight or its altitude can not be interpolated
bool AP_Mission::calc_rejoin_loc(const Location &start, const Mission_Command &end, const Vector3f &leg, float proportion, Location &rejoin_loc) const
{
    if ((end.id == MAV_CMD_NAV_SPLINE_WAYPOINT) || (end.id == MAV_CMD_NAV_ARC_WAYPOINT)) {
        return false;
    }

    // landings and zero altitudes are flown at the current altitude
    if (is_landing_type_cmd(end.id) || start.alt_is_zero() || end.content.location.alt_is_zero()) {
        return false;
    }

    // a zero lat/lng is flown at the current position
    if ((end.content.location.lat == 0) && (end.content.location.lng == 0)) {
        return false;
    }

    // the leg is flown in the frame of its end so the rejoin point takes that frame
    const Location &end_loc = end.content.location;
    const Location::AltFrame frame_end = end_loc.get_alt_frame();
    int32_t start_alt_cm, end_alt_cm;
    if (!start.get_alt_cm(frame_end, start_alt_cm) ||
        !end_loc.get_alt_cm(frame_end, end_alt_cm)) {
        return false;
    }

    // interpolate back from the end of the leg
    const float proportion_remaining = 1.0f - proportion;
    rejoin_loc = end_loc;
    rejoin_loc.offset(-leg.x * proportion_remaining, -leg.y * proportion_remaining);
    rejoin_loc.set_alt_cm(end_alt_cm - (end_alt_cm - start_alt_cm) * proportion_remaining, frame_end);
    return true;
}

// Approximate the distance travelled to return to the mission path. DO_JUMP commands are observed in look forward.
// Stop searching once reaching a landing or do-land-start
bool AP_Mission::distance_to_mission_leg(uint16_t start_index, uint16_t &search_remaining, float &rejoin_distance, uint16_t &rejoin_index, uint16_t &rejoin_leg_start_index, Location &rejoin_loc, const Location& current_loc)
{
    Location prev_loc;
    uint16_t prev_index = AP_MISSION_CMD_INDEX_NONE;
    bool jumped_since_prev = false;
    Mission_Command temp_cmd;
    rejoin_distance = -1;
    rejoin_index = -1;
    rejoin_leg_start_index = AP_MISSION_CMD_INDEX_NONE;
    bool ret = false;

    // look ahead on a private copy of the jump tracking so the running mission's jump counters are untouched
    jump_tracking_array_t jump_state;
    memcpy(jump_state, _jump_tracking, sizeof(jump_state));

    // run through remainder of mission to approximate a distance to landing
    uint16_t index = start_index;
    for (; search_remaining > 0; search_remaining--) {
        // get the next command; get_next_cmd advances index past it, following any jump taken
        const uint16_t scan_start = index;
        if (!get_next_cmd(index, temp_cmd, jump_state)) {
            // got to the end of the mission
            return ret;
        }
        // get_next_cmd skips over a DO_JUMP, so the command returned is not the one at scan_start
        if (temp_cmd.index != scan_start) {
            jumped_since_prev = true;
        }

        // only locations the vehicle navigates to form the track
        if (is_nav_cmd(temp_cmd) && stored_in_location(temp_cmd.id) && temp_cmd.content.location.initialised()) {
            if (prev_loc.lat == 0 && prev_loc.lng == 0) {
                // Need a valid previous location to do distance to leg calculation
                prev_loc = temp_cmd.content.location;
                prev_index = temp_cmd.index;
                jumped_since_prev = false;

                // single point dist calc
                rejoin_distance = prev_loc.get_distance_NED_alt_frame(current_loc).length();
                rejoin_index = temp_cmd.index;
                rejoin_leg_start_index = AP_MISSION_CMD_INDEX_NONE;
                ret = true;

            } else {
                // Calculate the distance to rejoin
                const Vector3f mission_vector = prev_loc.get_distance_NED_alt_frame(temp_cmd.content.location);
                if (!mission_vector.is_zero()) {
                    Vector3f pos = prev_loc.get_distance_NED_alt_frame(current_loc);

                    // proportion along the mission line of the closest point to pos
                    const float leg_proportion = constrain_float((pos * mission_vector) / mission_vector.length_squared(), 0, 1);
                    const Vector3f p = mission_vector * leg_proportion;

                    const float disttemp = (p - pos).length();

                    if (disttemp < rejoin_distance || is_negative(rejoin_distance)) {
                        rejoin_distance = disttemp;
                        rejoin_index = temp_cmd.index;
                        rejoin_leg_start_index = AP_MISSION_CMD_INDEX_NONE;

                        // a point part way along a leg can be flown to directly,
                        // otherwise rejoin at the wp at the end of the leg
                        if ((leg_proportion < 1) && !jumped_since_prev &&
                            calc_rejoin_loc(prev_loc, temp_cmd, mission_vector, leg_proportion, rejoin_loc)) {
                            rejoin_leg_start_index = prev_index;
                        }
                    }

                    ret = true;
                }

                // store wp location as previous
                prev_loc = temp_cmd.content.location;
                prev_index = temp_cmd.index;
                jumped_since_prev = false;
            }
        }

        if (is_landing_type_cmd(temp_cmd.id) || (temp_cmd.id == MAV_CMD_DO_LAND_START)) {
            // reached a landing!
            return ret;
        }
    }

    // reached end of loop without getting to a landing or DO_LAND_START
    return false;
}

// check if command is a landing type command.
bool AP_Mission::is_landing_type_cmd(uint16_t id) const
{
    switch (id) {
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_DO_PARACHUTE:
        return true;
    default:
        return false;
    }
}

// check if command is a takeoff type command.
bool AP_Mission::is_takeoff_type_cmd(uint16_t id) const
{
    switch (id) {
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        return true;
    default:
        return false;
    }
}

const char *AP_Mission::Mission_Command::type() const
{
    switch (id) {
    case MAV_CMD_NAV_WAYPOINT:
        return "WP";
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
        return "SplineWP";
    case MAV_CMD_NAV_ARC_WAYPOINT:
        return "ArcWP";
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return "RTL";
    case MAV_CMD_NAV_LOITER_UNLIM:
        return "LoitUnlim";
    case MAV_CMD_NAV_LOITER_TIME:
        return "LoitTime";
    case MAV_CMD_NAV_GUIDED_ENABLE:
        return "GuidedEnable";
    case MAV_CMD_NAV_LOITER_TURNS:
        return "LoitTurns";
    case MAV_CMD_NAV_LOITER_TO_ALT:
        return "LoitAltitude";
    case MAV_CMD_NAV_SET_YAW_SPEED:
        return "SetYawSpd";
#if AP_MISSION_WIDE_CMD_ENABLED
    case MAV_CMD_CONDITION_GATE:
        return "Gate";
#endif  // AP_MISSION_WIDE_CMD_ENABLED
    case MAV_CMD_CONDITION_DELAY:
        return "CondDelay";
    case MAV_CMD_CONDITION_DISTANCE:
        return "CondDist";
    case MAV_CMD_DO_CHANGE_SPEED:
        return "ChangeSpeed";
    case MAV_CMD_DO_SET_HOME:
        return "SetHome";
    case MAV_CMD_DO_SET_SERVO:
        return "SetServo";
    case MAV_CMD_DO_SET_RELAY:
        return "SetRelay";
    case MAV_CMD_DO_REPEAT_SERVO:
        return "RepeatServo";
    case MAV_CMD_DO_REPEAT_RELAY:
        return "RepeatRelay";
    case MAV_CMD_DO_DIGICAM_CONFIGURE:
        return "DigiCamCfg";
    case MAV_CMD_DO_DIGICAM_CONTROL:
        return "DigiCamCtrl";
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
        return "SetCamTrigDst";
    case MAV_CMD_DO_SET_ROI_LOCATION:
        return "SetROILocation";
    case MAV_CMD_DO_SET_ROI_NONE:
        return "SetROINone";
#if AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_ROI:
        return "SetROI";
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
    case MAV_CMD_DO_SET_REVERSE:
        return "SetReverse";
    case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
        return "SetRepeatDist";
    case MAV_CMD_DO_GUIDED_LIMITS:
        return "GuidedLimits";
    case MAV_CMD_NAV_TAKEOFF:
        return "Takeoff";
    case MAV_CMD_NAV_LAND:
        return "Land";
    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:
        return "ContinueAndChangeAlt";
    case MAV_CMD_NAV_ALTITUDE_WAIT:
        return "AltitudeWait";
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        return "VTOLTakeoff";
    case MAV_CMD_NAV_VTOL_LAND:
        return "VTOLLand";
    case MAV_CMD_DO_INVERTED_FLIGHT:
        return "InvertedFlight";
    case MAV_CMD_DO_FENCE_ENABLE:
        return "FenceEnable";
    case MAV_CMD_DO_AUTOTUNE_ENABLE:
        return "AutoTuneEnable";
    case MAV_CMD_DO_VTOL_TRANSITION:
        return "VTOLTransition";
    case MAV_CMD_DO_ENGINE_CONTROL:
        return "EngineControl";
    case MAV_CMD_CONDITION_YAW:
        return "CondYaw";
    case MAV_CMD_DO_RETURN_PATH_START:
        return "ReturnPathStart";
    case MAV_CMD_DO_LAND_START:
        return "LandStart";
    case MAV_CMD_NAV_DELAY:
        return "Delay";
#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:
        return "Gripper";
#endif
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        return "PayloadPlace";
#endif
    case MAV_CMD_DO_PARACHUTE:
        return "Parachute";
    case MAV_CMD_DO_SPRAYER:
        return "Sprayer";
    case MAV_CMD_DO_AUX_FUNCTION:
        return "AuxFunction";
#if AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_MOUNT_CONTROL:
        return "MountControl";
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
    case MAV_CMD_DO_WINCH:
        return "Winch";
    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
        return "Scripting";
    case MAV_CMD_DO_JUMP:
        return "Jump";
    case MAV_CMD_DO_JUMP_TAG:
        return "JumpToTag";
    case MAV_CMD_JUMP_TAG:
        return "Tag";
    case MAV_CMD_DO_GO_AROUND:
        return "Go Around";
#if AP_EXTERNAL_BINDING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        return "NavScriptTime";
#endif
    case MAV_CMD_NAV_ATTITUDE_TIME:
        return "NavAttitudeTime";
    case MAV_CMD_DO_PAUSE_CONTINUE:
        return "PauseContinue";
    case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
        return "GimbalPitchYaw";
    case MAV_CMD_IMAGE_START_CAPTURE:
        return "ImageStartCapture";
    case MAV_CMD_IMAGE_STOP_CAPTURE:
        return "ImageStopCapture";
    case MAV_CMD_SET_CAMERA_ZOOM:
        return "SetCameraZoom";
    case MAV_CMD_SET_CAMERA_FOCUS:
        return "SetCameraFocus";
    case MAV_CMD_SET_CAMERA_SOURCE:
        return "SetCameraSource";
    case MAV_CMD_VIDEO_START_CAPTURE:
        return "VideoStartCapture";
    case MAV_CMD_VIDEO_STOP_CAPTURE:
        return "VideoStopCapture";
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
        return "ROIWPNextOffset";
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    default:
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_HAL::panic("Mission command with ID %u has no string", id);
#endif
        return "?";
    }
}

/*
  get the command ID of a mission index. Caller should have checked the index is in range
 */
uint16_t AP_Mission::get_command_id(uint16_t index) const
{
    WITH_SEMAPHORE(_rsem);
    AP_Mission_Storage::Record record;
    return _storage.read(index, record) ? record.id() : 0;
}

/*
  return true if the mission item has a location
*/

bool AP_Mission::cmd_has_location(const uint16_t command)
{
    return stored_in_location(command);
}

#if AP_MISSION_INDEX_ENABLED
// index more commands, for as long as the time budget allows
void AP_Mission::index_update(uint32_t limit_us)
{
    // An upload can hold the semaphore for longer than the time budget. The
    // main loop does not wait for it
    if (!_rsem.take_nonblocking()) {
        return;
    }
    const IndexReader reader {*this};
    const uint32_t budget_us = MIN(limit_us, uint32_t(hal.util->get_soft_armed() ? AP_MISSION_INDEX_ARMED_US : AP_MISSION_INDEX_DISARMED_US));
    const uint32_t start_us = AP_HAL::micros();
    while (index_pending() &&
           _index.update(reader, _cmd_total, AP_HAL::millis(), AP_MISSION_INDEX_STEP_ITEMS) != 0 &&
           AP_HAL::micros() - start_us < budget_us) {
    }
    _rsem.give();
}

AP_Mission_Index::Failure AP_Mission::index_failure(uint16_t &item) const
{
    WITH_SEMAPHORE(_rsem);
    return _index.failure(item);
}

bool AP_Mission::index_pending() const
{
    WITH_SEMAPHORE(_rsem);
    return !_index.complete(_cmd_total);
}

AP_Mission::ScanResult AP_Mission::find_item(MAV_CMD command) const
{
    WITH_SEMAPHORE(_rsem);
    return _index.find(command, _cmd_total);
}

AP_Mission::ScanResult AP_Mission::find_zero_alt_takeoff() const
{
    WITH_SEMAPHORE(_rsem);
    return _index.zero_alt_takeoff(_cmd_total);
}

AP_Mission::ScanResult AP_Mission::shortest_land_leg_m(float &leg_m) const
{
    WITH_SEMAPHORE(_rsem);
    return _index.shortest_land_leg(_cmd_total, leg_m);
}

/*
  return true if the mission has a terrain relative item, or might
  while the index is being built
 */
bool AP_Mission::contains_terrain_alt_items(void) const
{
    WITH_SEMAPHORE(_rsem);
    return _index.terrain_alt(_cmd_total) != ScanResult::NOT_FOUND;
}
#else
/*
  see if the mission contains a particular item
 */
AP_Mission::ScanResult AP_Mission::find_item(MAV_CMD command) const
{
    const auto count = num_commands();
    for (uint16_t i = 1; i < count; i++) {
        if (get_command_id(i) != uint16_t(command)) {
            continue;
        }
        // confirm with full read
        Mission_Command tmp;
        if (!read_cmd_from_storage(i, tmp)) {
            continue;
        }
        if (tmp.id == command) {
            return ScanResult::FOUND;
        }
    }
    return ScanResult::NOT_FOUND;
}

// does the mission contain a takeoff command with zero altitude?
AP_Mission::ScanResult AP_Mission::find_zero_alt_takeoff() const
{
    const uint16_t num_commands = this->num_commands();
    for (uint16_t i = 1; i < num_commands; i++) {
        if (!is_takeoff_type_cmd(get_command_id(i))) {
            continue;
        }
        Mission_Command cmd;
        if (!read_cmd_from_storage(i, cmd)) {
            continue;
        }
        if (cmd.content.location.alt == 0) {
            return ScanResult::FOUND;
        }
    }
    return ScanResult::NOT_FOUND;
}

// length of the shortest waypoint to land leg
AP_Mission::ScanResult AP_Mission::shortest_land_leg_m(float &leg_m) const
{
    ScanResult result = ScanResult::NOT_FOUND;
    const uint16_t num_commands = this->num_commands();
    Mission_Command prev_cmd {};
    for (uint16_t i = 1; i < num_commands; i++) {
        Mission_Command cmd;
        if (!read_cmd_from_storage(i, cmd)) {
            break;
        }
        const bool land = cmd.id == MAV_CMD_NAV_LAND || cmd.id == MAV_CMD_NAV_VTOL_LAND ||
                          cmd.id == MAV_CMD_NAV_PAYLOAD_PLACE;
        if (land && prev_cmd.id == MAV_CMD_NAV_WAYPOINT) {
            const float dist = cmd.content.location.get_distance(prev_cmd.content.location);
            if (result == ScanResult::NOT_FOUND || dist < leg_m) {
                leg_m = dist;
                result = ScanResult::FOUND;
            }
        }
        prev_cmd = cmd;
    }
    return result;
}

/*
  return true if the mission has a terrain relative item.  ~2200us for 530 items on H7
 */
bool AP_Mission::contains_terrain_alt_items(void)
{
    if (_last_contains_relative_calculated_ms != _last_change_time_ms) {
        _contains_terrain_alt_items = calculate_contains_terrain_alt_items();
        _last_contains_relative_calculated_ms = _last_change_time_ms;
    }
    return _contains_terrain_alt_items;
}

bool AP_Mission::calculate_contains_terrain_alt_items(void) const
{
    const auto count = num_commands();
    for (uint16_t i = 1; i < count; i++) {
        if (!stored_in_location(get_command_id(i))) {
            continue;
        }
        Mission_Command tmp;
        if (!read_cmd_from_storage(i, tmp)) {
            continue;
        }
        if (stored_in_location(tmp.id) && tmp.content.location.terrain_alt) {
            return true;
        }
    }
    return false;
}
#endif // AP_MISSION_INDEX_ENABLED

// reset the mission history to prevent recalling previous mission histories after a mission restart.
void AP_Mission::reset_wp_history(void)
{
    for (uint8_t i = 0; i<AP_MISSION_MAX_WP_HISTORY; i++) {
        _wp_index_history[i] = AP_MISSION_CMD_INDEX_NONE;
    }
    _resume_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    _flags.resuming_mission = false;
    _repeat_dist = 0;
}

// store the latest reported position incase of mission exit and rewind resume
void AP_Mission::update_exit_position(void)
{
    if (!AP::ahrs().get_location(_exit_position)) {
        _exit_position.lat = 0;
        _exit_position.lng = 0;
    }
}

// calculate the location of the _resume_cmd wp and set as current
bool AP_Mission::calc_rewind_pos(Mission_Command& rewind_cmd)
{
    // check for a recent history
    if (_wp_index_history[LAST_WP_PASSED] == AP_MISSION_CMD_INDEX_NONE) {
        // no saved history so can't rewind
        return false;
    }

    // check that we have a valid exit position
    if (_exit_position.lat == 0 && _exit_position.lng == 0) {
        return false;
    }

    Mission_Command temp_cmd;
    float rewind_distance = _repeat_dist; //(m)
    uint16_t resume_index;
    Location prev_loc = _exit_position;

    for (int8_t i = (LAST_WP_PASSED); i>=0; i--) {

        // to get this far there has to be at least one 'passed wp' stored in history.  This is to check incase
        // of history array no being completely filled with valid waypoints upon resume.
        if (_wp_index_history[i] == AP_MISSION_CMD_INDEX_NONE) {
            // no more stored history
            resume_index = i+1;
            break;
        }

        if (!read_cmd_from_storage(_wp_index_history[i], temp_cmd)) {
            // if read from storage failed then don't use rewind
            return false;
        }

        // calculate distance
        float disttemp = prev_loc.get_distance(temp_cmd.content.location); //(m)
        rewind_distance -= disttemp;
        resume_index = i;

        if (rewind_distance <= 0.0f) {
            // history rewound enough distance to meet _repeat_dist requirement
            rewind_cmd = temp_cmd;
            break;
        }

        // store wp location as previous
        prev_loc = temp_cmd.content.location;
    }

    if (rewind_distance > 0.0f) {
        // then the history array was rewound all of the way without finding a wp distance > _repeat_dist distance.
        // the last read temp_cmd will be the furthest cmd back in the history array so resume to that.
        rewind_cmd = temp_cmd;
        return true;
    }

    // if we have got this far the desired rewind distance lies between two waypoints stored in history array.
    // calculate the location for the mission to resume

    // the last wp read from storage is the wp that is before the resume wp in the mission order
    Location passed_wp_loc = temp_cmd.content.location;

    // fetch next destination wp
    if (!read_cmd_from_storage(_wp_index_history[resume_index+1], temp_cmd)) {
        // if read from storage failed then don't use rewind
        return false;
    }

    // determine the length of the mission leg that the resume wp lies in
    float leg_length = passed_wp_loc.get_distance(temp_cmd.content.location); //(m)

    // calculate the percentage along the leg that resume wp will be positioned
    float leg_percent = fabsf(rewind_distance)/leg_length;

    // calculate difference vector of mission leg
    Vector3f dist_vec = passed_wp_loc.get_distance_NED(temp_cmd.content.location);

    // calculate the resume wp position
    rewind_cmd.content.location.offset(dist_vec.x * leg_percent, dist_vec.y * leg_percent);
    rewind_cmd.content.location.offset_up_m(-dist_vec.z * leg_percent);

    // The rewind_cmd.index has the index of the 'last passed wp' from the history array.  This ensures that the mission order
    // continues as planned without further intervention.  The resume wp is not written to memory so will not perminantely change the mission.

    // if we got this far then mission rewind position was successfully calculated
    return true;
}

/*
  handle format conversion of storage format to allow us to update
  format to take advantage of new packing. This is particularly useful
  for conversion to Float16 to get extra parameter space
*/
void AP_Mission::format_conversion(uint8_t tag_byte, const Mission_Command &cmd, PackedContent &packed_content) const
{
    if (tag_byte == 0 && (cmd.id == MAV_CMD_VIDEO_START_CAPTURE || cmd.id == MAV_CMD_VIDEO_STOP_CAPTURE)) {
        // Old video items stored only the first byte (legacy camera slot).
        memset(&packed_content.bytes[1], 0, sizeof(packed_content.bytes) - 1);
    }
#if AP_EXTERNAL_BINDING_ENABLED
    if (tag_byte == 0 && cmd.id == MAV_CMD_NAV_SCRIPT_TIME) {
        // PARAMETER_CONVERSION - Added: Oct-2022 for ArduPilot-4.4
        struct nav_script_time_Command_tag0 old_fmt;
        struct nav_script_time_Command new_fmt;
        memcpy((void*)&old_fmt, packed_content.bytes, sizeof(old_fmt));
        new_fmt.command = old_fmt.command;
        new_fmt.timeout_s = old_fmt.timeout_s;
        new_fmt.arg1.set(old_fmt.arg1);
        new_fmt.arg2.set(old_fmt.arg2);
        new_fmt.arg3 = 0;
        new_fmt.arg4 = 0;
        memcpy(packed_content.bytes, (void*)&new_fmt, sizeof(new_fmt));
    }
#endif
}

// Helpers to fill in location for scripting
#if AP_EXTERNAL_BINDING_ENABLED
bool AP_Mission::jump_to_landing_sequence(void)
{
    Location loc;
    if (AP::ahrs().get_location(loc)) {
        return jump_to_landing_sequence(loc);
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Unable to start landing sequence");
    return false;
}

bool AP_Mission::jump_to_abort_landing_sequence(void)
{
    Location loc;
    if (AP::ahrs().get_location(loc)) {
        return jump_to_abort_landing_sequence(loc);
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Unable to start find a landing abort sequence");
    return false;
}
#endif // AP_EXTERNAL_BINDING_ENABLED


// singleton instance
AP_Mission *AP_Mission::_singleton;

namespace AP
{

AP_Mission &mission()
{
    return *(AP_Mission::get_singleton());
}

}

#endif  // AP_MISSION_ENABLED
