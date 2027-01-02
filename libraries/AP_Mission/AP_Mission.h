/// @file    AP_Mission.h
/// @brief   Handles the MAVLINK command mission stack.  Reads and writes mission to storage.

/*
 *   The AP_Mission library:
 *   - responsible for managing a list of commands made up of "nav", "do" and "conditional" commands
 *   - reads and writes the mission commands to storage.
 *   - provides easy access to current, previous and upcoming waypoints
 *   - calls main program's command execution and verify functions.
 *   - accounts for the DO_JUMP command
 *
 */
#pragma once

#include "AP_Mission_config.h"

#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>
#include <AP_Common/float16.h>

// definitions
#define AP_MISSION_EEPROM_VERSION           0x65AE  // version number stored in first four bytes of eeprom.  increment this by one when eeprom format is changed
#define AP_MISSION_EEPROM_COMMAND_SIZE      15      // size in bytes of all mission commands

#ifndef AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_500
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 100     // allow up to 100 do-jump commands
#else
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 15      // allow up to 15 do-jump commands
#endif
#endif

#define AP_MISSION_JUMP_REPEAT_FOREVER      -1      // when do-jump command's repeat count is -1 this means endless repeat

#define AP_MISSION_CMD_ID_NONE              0       // mavlink cmd id of zero means invalid or missing command
#define AP_MISSION_CMD_INDEX_NONE           65535   // command index of 65535 means invalid or missing command
#define AP_MISSION_JUMP_TIMES_MAX           32767   // maximum number of times a jump can be executed.  Used when jump tracking fails (i.e. when too many jumps in mission)

#define AP_MISSION_FIRST_REAL_COMMAND       1       // command #0 reserved to hold home position

#define AP_MISSION_RESTART_DEFAULT          0       // resume the mission from the last command run by default

#define AP_MISSION_OPTIONS_DEFAULT          0       // Do not clear the mission when rebooting

#define AP_MISSION_MAX_WP_HISTORY           7       // The maximum number of previous wp commands that will be stored from the active missions history
#define LAST_WP_PASSED (AP_MISSION_MAX_WP_HISTORY-2)

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#define AP_MISSION_SDCARD_FILENAME "APM/mission.stg"
#else
#define AP_MISSION_SDCARD_FILENAME "mission.stg"
#endif

#include "AP_Mission_Storage.h"
#include "AP_Mission_Index.h"

union PackedContent;

/// @class    AP_Mission
/// @brief    Object managing Mission
class AP_Mission
{

public:
    // jump command structure
    struct PACKED Jump_Command {
        uint16_t target;        // target command id
        int16_t num_times;      // num times to repeat.  -1 = repeat forever
    };

    // condition delay command structure
    struct PACKED Conditional_Delay_Command {
        float seconds;          // period of delay in seconds
    };

    // condition delay command structure
    struct PACKED Conditional_Distance_Command {
        float meters;           // distance from next waypoint in meters
    };

    // condition yaw command structure
    struct PACKED Yaw_Command {
        float angle_deg;        // target angle in degrees (0=north, 90=east)
        float turn_rate_dps;    // turn rate in degrees / second (0=use default)
        int8_t direction;       // -1 = ccw, +1 = cw
        uint8_t relative_angle; // 0 = absolute angle, 1 = relative angle
    };

    // change speed command structure
    struct PACKED Change_Speed_Command {
        uint8_t speed_type;     // 0=airspeed, 1=ground speed
        float target_ms;        // target speed in m/s, -1 means no change
        float throttle_pct;     // throttle as a percentage (i.e. 1 ~ 100), 0 means no change
    };

    // set relay command structure
    struct PACKED Set_Relay_Command {
        uint8_t num;            // relay number from 1 to 4
        uint8_t state;          // on = 3.3V or 5V (depending upon board), off = 0V.  only used for do-set-relay, not for do-repeat-relay
    };

    // repeat relay command structure
    struct PACKED Repeat_Relay_Command {
        uint8_t num;            // relay number from 1 to 4
        int16_t repeat_count;   // number of times to trigger the relay
        float cycle_time;       // cycle time in seconds (the time between peaks or the time the relay is on and off for each cycle?)
    };

    // set servo command structure
    struct PACKED Set_Servo_Command {
        uint8_t channel;        // servo channel
        uint16_t pwm;           // pwm value for servo
    };

    // repeat servo command structure
    struct PACKED Repeat_Servo_Command {
        uint8_t channel;        // servo channel
        uint16_t pwm;           // pwm value for servo
        int16_t repeat_count;   // number of times to move the servo (returns to trim in between)
        float cycle_time;       // cycle time in seconds (the time between peaks or the time the servo is at the specified pwm value for each cycle?)
    };

    // mount control command structure
    struct PACKED Mount_Control {
        float pitch;            // pitch angle in degrees
        float roll;             // roll angle in degrees
        float yaw;              // yaw angle (relative to vehicle heading) in degrees
    };

    // digicam control command structure
    struct PACKED Digicam_Configure {
        uint8_t shooting_mode;  // ProgramAuto = 1, AV = 2, TV = 3, Man=4, IntelligentAuto=5, SuperiorAuto=6
        uint16_t shutter_speed;
        uint8_t aperture;       // F stop number * 10
        uint16_t ISO;           // 80, 100, 200, etc
        uint8_t exposure_type;
        uint8_t cmd_id;
        float engine_cutoff_time;   // seconds
    };

    // digicam control command structure
    struct PACKED Digicam_Control {
        uint8_t session;        // 1 = on, 0 = off
        uint8_t zoom_pos;
        int8_t zoom_step;       // +1 = zoom in, -1 = zoom out
        uint8_t focus_lock;
        uint8_t shooting_cmd;
        uint8_t cmd_id;
    };

    // set cam trigger distance command structure
    struct PACKED Cam_Trigg_Distance {
        float meters;           // distance
        uint8_t trigger;        // triggers one image capture immediately
        uint8_t camera_id;      // which camera to trigger
    };

    // gripper command structure
    struct PACKED Gripper_Command {
        uint8_t num;            // gripper number
        uint8_t action;         // action (0 = release, 1 = grab)
    };

    // AUX_FUNCTION command structure
    struct PACKED AuxFunction {
        uint16_t function;  // from RC_Channel::AUX_FUNC
        uint8_t switchpos;  // from RC_Channel::AuxSwitchPos
    };

    // high altitude balloon altitude wait
    struct PACKED Altitude_Wait {
        float altitude; // meters
        float descent_rate; // m/s
        uint8_t wiggle_time; // seconds
    };

    // nav guided command
    struct PACKED Guided_Limits_Command {
        // max time is held in p1 field
        float alt_min;          // min alt below which the command will be aborted.  0 for no lower alt limit
        float alt_max;          // max alt above which the command will be aborted.  0 for no upper alt limit
        float horiz_max;        // max horizontal distance the vehicle can move before the command will be aborted.  0 for no horizontal limit
    };

    // do VTOL transition
    struct PACKED Do_VTOL_Transition {
        uint8_t target_state;
    };

    // navigation delay command structure
    struct PACKED Navigation_Delay_Command {
        float seconds; // period of delay in seconds
        int8_t hour_utc; // absolute time's hour (utc)
        int8_t min_utc; // absolute time's min (utc)
        int8_t sec_utc; // absolute time's sec (utc)
    };

    // DO_ENGINE_CONTROL support
    struct PACKED Do_Engine_Control {
        bool start_control; // start or stop engine
        bool cold_start; // use cold start procedure
        uint16_t height_delay_cm; // height delay for start
        bool allow_disarmed_start; // allow starting the engine while disarmed
    };

    // NAV_SET_YAW_SPEED support
    struct PACKED Set_Yaw_Speed {
        float angle_deg;        // target angle in degrees (0=north, 90=east)
        float speed;            // speed in meters/second
        uint8_t relative_angle; // 0 = absolute angle, 1 = relative angle
    };

    // winch command structure
    struct PACKED Winch_Command {
        uint8_t num;            // winch number
        uint8_t action;         // action (0 = relax, 1 = length control, 2 = rate control)
        float release_length;   // cable distance to unwind in meters, negative numbers to wind in cable
        float release_rate;     // release rate in meters/second
    };

    // Scripting command structure
    struct PACKED scripting_Command {
        float p1;
        float p2;
        float p3;
    };

#if AP_EXTERNAL_BINDING_ENABLED
    // Scripting NAV command old version of storage format
    struct PACKED nav_script_time_Command_tag0 {
        uint8_t command;
        uint8_t timeout_s;
        float arg1;
        float arg2;
    };

    // Scripting NAV command, new version of storage format
    struct PACKED nav_script_time_Command {
        uint8_t command;
        uint8_t timeout_s;
        Float16_t arg1;
        Float16_t arg2;
        // last 2 arguments need to be integers due to MISSION_ITEM_INT encoding
        int16_t arg3;
        int16_t arg4;
    };
#endif

    // Scripting NAV command (with verify)
    struct PACKED nav_attitude_time_Command {
        uint16_t time_sec;
        int16_t roll_deg;
        int8_t pitch_deg;
        int16_t yaw_deg;
        int16_t climb_rate;
    };

    // MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW support
    struct PACKED gimbal_manager_pitchyaw_Command {
        int8_t pitch_angle_deg;
        int16_t yaw_angle_deg;
        int8_t pitch_rate_degs;
        int8_t yaw_rate_degs;
        uint8_t flags;
        uint8_t gimbal_id;
    };

    // MAV_CMD_IMAGE_START_CAPTURE support
    struct PACKED image_start_capture_Command {
        uint8_t instance;
        float interval_s;
        uint16_t total_num_images;
        uint16_t start_seq_number;
    };

    // MAV_CMD_SET_CAMERA_ZOOM support
    struct PACKED set_camera_zoom_Command {
        uint8_t zoom_type;
        float zoom_value;
        uint8_t camera_id;
    };

    // MAV_CMD_SET_CAMERA_FOCUS support
    struct PACKED set_camera_focus_Command {
        uint8_t focus_type;
        float focus_value;
        uint8_t camera_id;
    };

    // MAV_CMD_SET_CAMERA_SOURCE support
    struct PACKED set_camera_source_Command {
        uint8_t instance;
        uint8_t primary_source;
        uint8_t secondary_source;
    };

    // MAV_CMD_VIDEO_START_CAPTURE support
    struct PACKED video_start_capture_Command {
        uint8_t video_stream_id;
        uint8_t camera_id;
        float status_frequency;
    };

    // MAV_CMD_VIDEO_STOP_CAPTURE support
    struct PACKED video_stop_capture_Command {
        uint8_t video_stream_id;
        uint8_t camera_id;
    };

#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    // MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET support
    struct PACKED ROI_WPNext_Offset_Command {
        int16_t roll_offset_cd;
        int16_t pitch_offset_cd;
        int16_t yaw_offset_cd;
        uint8_t gimbal_id;
    };
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

    union Content {
        // jump structure
        Jump_Command jump;

        // conditional delay
        Conditional_Delay_Command delay;

        // conditional distance
        Conditional_Distance_Command distance;

        // conditional yaw
        Yaw_Command yaw;

        // change speed
        Change_Speed_Command speed;

        // do-set-relay
        Set_Relay_Command relay;

        // do-repeat-relay
        Repeat_Relay_Command repeat_relay;

        // do-set-servo
        Set_Servo_Command servo;

        // do-repeate-servo
        Repeat_Servo_Command repeat_servo;

        // mount control
        Mount_Control mount_control;

        // camera configure
        Digicam_Configure digicam_configure;

        // camera control
        Digicam_Control digicam_control;

        // cam trigg distance
        Cam_Trigg_Distance cam_trigg_dist;

        // do-gripper
        Gripper_Command gripper;

        // arbitrary aux function
        AuxFunction auxfunction;

        // do-guided-limits
        Guided_Limits_Command guided_limits;

        // high altitude balloon altitude wait
        Altitude_Wait altitude_wait;

        // do vtol transition
        Do_VTOL_Transition do_vtol_transition;

        // DO_ENGINE_CONTROL
        Do_Engine_Control do_engine_control;

        // navigation delay
        Navigation_Delay_Command nav_delay;

        // NAV_SET_YAW_SPEED support
        Set_Yaw_Speed set_yaw_speed;

        // do-winch
        Winch_Command winch;

        // do scripting
        scripting_Command scripting;

#if AP_EXTERNAL_BINDING_ENABLED
        // nav scripting
        nav_script_time_Command nav_script_time;
#endif

        // nav attitude time
        nav_attitude_time_Command nav_attitude_time;

        // MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW
        gimbal_manager_pitchyaw_Command gimbal_manager_pitchyaw;

        // MAV_CMD_IMAGE_START_CAPTURE support
        image_start_capture_Command image_start_capture;

        // MAV_CMD_SET_CAMERA_ZOOM support
        set_camera_zoom_Command set_camera_zoom;

        // MAV_CMD_SET_CAMERA_FOCUS support
        set_camera_focus_Command set_camera_focus;

        // MAV_CMD_SET_CAMEARA_SOURCE support
        set_camera_source_Command set_camera_source;

        // MAV_CMD_VIDEO_START_CAPTURE support
        video_start_capture_Command video_start_capture;

        // MAV_CMD_VIDEO_STOP_CAPTURE support
        video_stop_capture_Command video_stop_capture;

#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
        // MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET
        ROI_WPNext_Offset_Command wpnext_offset;
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

        // location
        Location location{};      // Waypoint location
    };

    // command structure
    struct Mission_Command {
        uint16_t index;             // this commands position in the command list
        uint16_t id;                // mavlink command id
        uint16_t p1;                // general purpose parameter 1
        Content content;

        // for items which store in location, we offer a few more bits
        // of storage:
        uint8_t type_specific_bits;  // bitmask of set/unset bits

        // return a human-readable interpretation of the ID stored in this command
        const char *type() const;

        // comparison operator. A yaw which no vehicle flies only changes
        // what is downloaded, so it does not make a different command
        bool operator ==(const Mission_Command &b) const;
        bool operator !=(const Mission_Command &b) const { return !operator==(b); }

#if AP_MISSION_EXTENSIONS_ENABLED
        bool has_extension;
        bool inexact;   // values were sent which cannot be stored
        AP_Mission_Storage::Extension extension;
#endif

        float waypoint_acceptance_m() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return extension.param2;
            }
#endif
            return LOWBYTE(p1);
        }

        float waypoint_passby_m() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return MAX(0.0f, extension.param3);
            }
#endif
            return HIGHBYTE(p1);
        }

        // A one-value extension stores the wire value (or magnitude for
        // signed location commands) in its first float, regardless of slot.
        float precise_scalar(float legacy) const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return extension.param1;
            }
#endif
            return legacy;
        }

        float precise_p1() const {
            return precise_scalar(p1);
        }

        uint32_t guided_timeout_ms() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return uint32_t(ceilf(extension.param1 * 1000.0f));
            }
#endif
            return uint32_t(p1) * 1000U;
        }

        float payload_descent_m() const {
            return precise_scalar(p1 * 0.01f);
        }

        // Access the four floating-point MAVLink parameters without
        // changing packed command layouts used by legacy firmware.
        float precise_param(uint8_t number, float legacy) const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                switch (number) {
                case 1:
                    return extension.param1;
                case 2:
                    return extension.param2;
                case 3:
                    return extension.param3;
                case 4:
                    return extension.param4;
                }
            }
#endif
            return legacy;
        }

        float get_loiter_turns() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return extension.param1;
            }
#endif
            return LOWBYTE(p1) * ((type_specific_bits & 2U) ? 1.0f / 256 : 1.0f);
        }

        float get_loiter_time_s() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return extension.param1;
            }
#endif
            return p1;
        }

        uint32_t get_loiter_time_ms() const {
            const float seconds = get_loiter_time_s();
            const uint32_t whole = uint32_t(seconds);
            return whole * 1000U + uint32_t(roundf((seconds - whole) * 1000.0f));
        }

        float get_loiter_radius_m() const {
#if AP_MISSION_EXTENSIONS_ENABLED
            if (has_extension) {
                return fabsf(extension.param3);
            }
#endif
            if (id == MAV_CMD_NAV_LOITER_TIME) {
                return 0; // use configured radius for old records
            }
            return HIGHBYTE(p1) * ((id == MAV_CMD_NAV_LOITER_TURNS && (type_specific_bits & 1U)) ? 10 : 1);
        }

        /*
          return the arc angle in radians for an ARC_WAYPOINT command
          this has special handling for arc waypoints using cmd.p1 and loiter_ccw
         */
        float get_arc_angle_rad(void) const {
            const float sign = (content.location.loiter_ccw == 0) ? 1.0f : -1.0f;
            return radians(precise_p1() * sign);
        }
    };


    // main program function pointers
    FUNCTOR_TYPEDEF(mission_cmd_fn_t, bool, const Mission_Command&);
    FUNCTOR_TYPEDEF(mission_complete_fn_t, void);

    // constructor
    AP_Mission(mission_cmd_fn_t cmd_start_fn, mission_cmd_fn_t cmd_verify_fn, mission_complete_fn_t mission_complete_fn) :
        _cmd_start_fn(cmd_start_fn),
        _cmd_verify_fn(cmd_verify_fn),
        _mission_complete_fn(mission_complete_fn),
        _prev_nav_cmd_id(AP_MISSION_CMD_ID_NONE),
        _prev_nav_cmd_index(AP_MISSION_CMD_INDEX_NONE),
        _prev_nav_cmd_wp_index(AP_MISSION_CMD_INDEX_NONE)
    {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        if (_singleton != nullptr) {
            AP_HAL::panic("Mission must be singleton");
        }
#endif
        _singleton = this;

        // load parameter defaults
        AP_Param::setup_object_defaults(this, var_info);

        // clear commands
        _nav_cmd.index = AP_MISSION_CMD_INDEX_NONE;
        _do_cmd.index = AP_MISSION_CMD_INDEX_NONE;
    }

    // get singleton instance
    static AP_Mission *get_singleton()
    {
        return _singleton;
    }

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Mission);

    // mission state enumeration
    enum mission_state {
        MISSION_STOPPED=0,
        MISSION_RUNNING=1,
        MISSION_COMPLETE=2
    };

    ///
    /// public mission methods
    ///

    /// init - initialises this library including checks the version in eeprom matches this library
    void init();

    /// status - returns the status of the mission (i.e. Mission_Started, Mission_Complete, Mission_Stopped
    mission_state state() const
    {
        return _flags.state;
    }

    /// num_commands - returns total number of commands in the mission
    ///                 this number includes offset 0, the home location
    uint16_t num_commands() const
    {
        return _cmd_total;
    }


    /// reset_inexact_report - a warning is sent the first time that exact values are not kept.
    ///     Uploads call this so that there is at most one for each of them
    void reset_inexact_report() {
#if AP_MISSION_EXTENSIONS_ENABLED
        _inexact_reported = false;
#endif // AP_MISSION_EXTENSIONS_ENABLED
    }

    /// num_commands_max - returns maximum number of commands that can be stored
    uint16_t num_commands_max() const {
        // a clear or a whole new mission may reinitialise storage of an unknown format
        return _unknown_format ? _storage.capacity() : _commands_max;
    }

    // true if the storage holds a format this firmware does not know. It is
    // reinitialised by a clear or an upload of a whole mission.
    bool unknown_format() const { return _unknown_format; }

    // Present - returns true if there is a mission currently loaded, ignoring home which is stored in index 0
    bool present() const { return _cmd_total > 1; }

    /// start - resets current commands to point to the beginning of the mission
    ///     To-Do: should we validate the mission first and return true/false?
    void start();

    /// stop - stops mission execution.  subsequent calls to update() will have no effect until the mission is started or resumed
    void stop();

    /// resume - continues the mission execution from where we last left off
    ///     previous running commands will be re-initialised
    void resume();

    /// start_or_resume - if MIS_AUTORESTART=0 this will call resume(), otherwise it will call start()
    void start_or_resume();

    /// check mission starts with a takeoff command
    bool starts_with_takeoff_cmd();

    /// reset - reset mission to the first command
    void reset();

    /// reset_jump_counters - reset DO_JUMP counters to their initial values without affecting current position
    void reset_jump_counters() { init_jump_tracking(); }

    /// clear - clears out mission
    bool clear();

    /// truncate - truncate any mission items beyond given index
    void truncate(uint16_t index);

    /// update - ensures the command queues are loaded with the next command and calls main programs command_init and command_verify functions to progress the mission
    ///     should be called at 10hz or higher
    void update();

    ///
    /// public command methods
    ///

    /// add_cmd - adds a command to the end of the command list and writes to storage
    ///     returns true if successfully added, false on failure
    ///     cmd.index is updated with it's new position in the mission
    bool add_cmd(Mission_Command& cmd);

    /// replace_cmd - replaces the command at position 'index' in the command list with the provided cmd
    ///     replacing the current active command will have no effect until the command is restarted
    ///     returns true if successfully replaced, false on failure
    ///     replacing_rest is true if every later command is about to be replaced as well, so the
    ///     exact parameters stored for them can be dropped if their space is needed
    bool replace_cmd(uint16_t index, const Mission_Command& cmd, bool replacing_rest = false);

    /// is_nav_cmd - returns true if the command's id is a "navigation" command, false if "do" or "conditional" command
    static bool is_nav_cmd(const Mission_Command& cmd);

    // check if command is a takeoff type command.
    bool is_takeoff_type_cmd(uint16_t id) const;

    /// get_current_nav_cmd - returns the current "navigation" command
    const Mission_Command& get_current_nav_cmd() const
    {
        return _nav_cmd;
    }

    /// get_current_nav_index - returns the current "navigation" command index
    /// Note that this will return 0 if there is no command. This is
    /// used in MAVLink reporting of the mission command
    uint16_t get_current_nav_index() const
    {
        return _nav_cmd.index==AP_MISSION_CMD_INDEX_NONE?0:_nav_cmd.index;
    }

    /// get_current_nav_id - return the id of the current nav command
    uint16_t get_current_nav_id() const
    {
        return _nav_cmd.id;
    }

    /// get_prev_nav_cmd_id - returns the previous "navigation" command id
    ///     if there was no previous nav command it returns AP_MISSION_CMD_ID_NONE
    ///     we do not return the entire command to save on RAM
    uint16_t get_prev_nav_cmd_id() const
    {
        return _prev_nav_cmd_id;
    }

    /// get_prev_nav_cmd_index - returns the previous "navigation" commands index (i.e. position in the mission command list)
    ///     if there was no previous nav command it returns AP_MISSION_CMD_INDEX_NONE
    ///     we do not return the entire command to save on RAM
    uint16_t get_prev_nav_cmd_index() const
    {
        return _prev_nav_cmd_index;
    }

    /// nav_cmd_follows_prev - true if the current nav command was started because the previous
    ///     nav command completed or was skipped.  False if it was started from outside the sequence:
    ///     mission start, resume, set_current_cmd or a restart of the current command
    bool nav_cmd_follows_prev() const
    {
        return _flags.nav_cmd_follows_prev;
    }

    /// get_prev_nav_cmd_with_wp_index - returns the previous "navigation" commands index that contains a waypoint (i.e. position in the mission command list)
    ///     if there was no previous nav command it returns AP_MISSION_CMD_INDEX_NONE
    ///     we do not return the entire command to save on RAM
    uint16_t get_prev_nav_cmd_with_wp_index() const
    {
        return _prev_nav_cmd_wp_index;
    }

    /// get_next_nav_cmd - gets next "navigation" command found at or after start_index
    ///     returns true if found, false if not found (i.e. reached end of mission command list)
    ///     accounts for do_jump commands
    bool get_next_nav_cmd(uint16_t start_index, Mission_Command& cmd);

    /// get the ground course of the next navigation leg in centidegrees
    /// from 0 36000. Return default_angle if next navigation
    /// leg cannot be determined
    int32_t get_next_ground_course_cd(int32_t default_angle);

    /// get_current_do_cmd - returns active "do" command
    const Mission_Command& get_current_do_cmd() const
    {
        return _do_cmd;
    }

    /// get_current_do_cmd_id - returns id of the active "do" command
    uint16_t get_current_do_cmd_id() const
    {
        return _do_cmd.id;
    }

    // set_current_cmd - jumps to command specified by index
    bool set_current_cmd(uint16_t index);

    // restart current navigation command.  Used to handle external changes to mission
    // returns true on success, false if current nav command has been deleted
    bool restart_current_nav_cmd();

    // fast call to get command ID of a mission index
    uint16_t get_command_id(uint16_t index) const;

    /// load_cmd_from_storage - load command from storage
    ///     true is return if successful
    bool read_cmd_from_storage(uint16_t index, Mission_Command& cmd) const;

    /// write_home_to_storage - writes the special purpose cmd 0 (home) to storage
    ///     home is taken directly from ahrs
    void write_home_to_storage();

    static MAV_MISSION_RESULT convert_MISSION_ITEM_to_MISSION_ITEM_INT(const mavlink_mission_item_t &mission_item,
            mavlink_mission_item_int_t &mission_item_int) WARN_IF_UNUSED;
    static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_MISSION_ITEM(const mavlink_mission_item_int_t &mission_item_int,
            mavlink_mission_item_t &mission_item) WARN_IF_UNUSED;

    // mavlink_int_to_mission_cmd - converts mavlink message to an AP_Mission::Mission_Command object which can be stored to eeprom
    //  return MAV_MISSION_ACCEPTED on success, MAV_MISSION_RESULT error on failure
    static MAV_MISSION_RESULT mavlink_int_to_mission_cmd(const mavlink_mission_item_int_t& packet, AP_Mission::Mission_Command& cmd);

    // mission_cmd_to_mavlink_int - converts an AP_Mission::Mission_Command object to a mavlink message which can be sent to the GCS
    //  return true on success, false on failure
    static bool mission_cmd_to_mavlink_int(const AP_Mission::Mission_Command& cmd, mavlink_mission_item_int_t& packet);

    // return the last time the mission changed in milliseconds
    uint32_t last_change_time_ms(void) const
    {
        return _last_change_time_ms;
    }

    // find the nearest landing sequence starting point (DO_LAND_START) and
    // return its index.  Returns 0 if no appropriate DO_LAND_START point can
    // be found.
    uint16_t get_landing_sequence_start(const Location &current_loc);

    // find the nearest landing sequence starting point (DO_LAND_START) and
    // switch to that mission item.  Returns false if no DO_LAND_START
    // available.
    bool jump_to_landing_sequence(const Location &current_loc);

    // jumps the mission to the closest landing abort that is planned, returns false if unable to find a valid abort
    bool jump_to_abort_landing_sequence(const Location &current_loc);

    // Scripting helpers for the above functions to fill in the location
#if AP_EXTERNAL_BINDING_ENABLED
    bool jump_to_landing_sequence(void);
    bool jump_to_abort_landing_sequence(void);
#endif

    // join the mission at the closest point after a DO_RETURN_PATH_START and before DO_LAND_START or landing
    // if that point is part way along a leg the vehicle flies to it and then follows the leg
    bool jump_to_closest_mission_leg(const Location &current_loc);

    // check which is the shortest route to landing an RTL via a DO_LAND_START or continuing on the current mission plan
    bool is_best_land_sequence(const Location &current_loc);

    // set in_landing_sequence flag
    void set_in_landing_sequence_flag(bool flag)
    {
        _flags.in_landing_sequence = flag;
    }

    // get in_landing_sequence flag
    bool get_in_landing_sequence_flag() const {
        return _flags.in_landing_sequence;
    }

    // get in_return_path flag
    bool get_in_return_path_flag() const {
        return _flags.in_return_path;
    }

    // force mission to resume when start_or_resume() is called
    void set_force_resume(bool force_resume)
    {
        _force_resume = force_resume;
    }

    // returns true if configured to resume
    bool is_resume() const { return _restart == 0 || _force_resume; }

    // get a reference to the AP_Mission semaphore, allowing an external caller to lock the
    // storage while working with multiple waypoints
    HAL_Semaphore &get_semaphore(void)
    {
        return _rsem;
    }

#if AP_MISSION_ENABLED
    // what the mission contains. PENDING means the answer is not known yet
    // and FAILED that it cannot be given, see index_failure()
    using ScanResult = AP_Mission_Index::Result;

    // does the mission contain this command?
    ScanResult find_item(MAV_CMD command) const;

    // does it contain a takeoff command with zero altitude?
    ScanResult find_zero_alt_takeoff() const;

    // length of the shortest waypoint to land leg (NAV_LAND, NAV_VTOL_LAND
    // and NAV_PAYLOAD_PLACE preceded by a NAV_WAYPOINT). NOT_FOUND if none
    ScanResult shortest_land_leg_m(float &leg_m) const;
#endif // AP_MISSION_ENABLED

#if AP_MISSION_INDEX_ENABLED
    // why the index cannot answer, if it cannot. item is the unreadable command
    AP_Mission_Index::Failure index_failure(uint16_t &item) const;

    // true while the index is still being built
    bool index_pending() const;

    // index more commands for up to limit_us; called from the vehicle scheduler
    void index_update(uint32_t limit_us);

    // true if the mission has a terrain relative mission item, or might
    // have while the index is still being built
    bool contains_terrain_alt_items(void) const;
#else
    bool index_pending() const { return false; }

    // returns true if the mission has a terrain relative mission item
    bool contains_terrain_alt_items(void);
#endif // AP_MISSION_INDEX_ENABLED
    
    // returns true if the mission cmd has a location
    static bool cmd_has_location(const uint16_t command);

    // reset the mission history to prevent recalling previous mission histories when restarting missions.
    void reset_wp_history(void);

    /*
      Option::FailsafeToBestLanding -  continue mission
      logic after a land if the next waypoint is a takeoff. If this
      is false then after a landing is complete the vehicle should 
      disarm and mission logic should stop
     */
    enum class Option {
        CLEAR_ON_BOOT            = (1U<<0), // clear mission on vehicle boot
        FAILSAFE_TO_BEST_LANDING = (1U<<1), // on failsafe, find fastest path along mission home
        CONTINUE_AFTER_LAND      = (1U<<2), // continue running mission (do not disarm) after land if takeoff is next waypoint
        DONT_ZERO_COUNTER        = (1U<<3), // don't zero counter on completion
    };
    bool option_is_set(Option option) const {
        return (_options.get() & (uint16_t)option) != 0;
    }

    bool continue_after_land_check_for_takeoff(void);
    bool continue_after_land(void) const {
        return option_is_set(Option::CONTINUE_AFTER_LAND);
    }

    // user settable parameters
    static const struct AP_Param::GroupInfo var_info[];

    // allow lua to get/set any WP items in any order in a mavlink-ish kinda way.
    bool get_item(uint16_t index, mavlink_mission_item_int_t& result) const ;
    bool set_item(uint16_t index, mavlink_mission_item_int_t& source) ;

    // Jump Tags. When a JUMP_TAG is run in the mission, either via DO_JUMP_TAG or
    // by just being the next item, the tag is remembered and the age is set to 1.
    // Only the most recent tag is remembered. It's age is how many NAV items have
    // progressed since the tag was seen. While executing the tag, the
    // age will be 1. The next NAV command after it will tick the age to 2, and so on.
    bool get_last_jump_tag(uint16_t &tag, uint16_t &age) const;

    // Set the mission index to the first JUMP_TAG with this tag.
    // Returns true on success, else false if no appropriate JUMP_TAG match can be found or if setting the index failed
    bool jump_to_tag(const uint16_t tag);

    // find the first JUMP_TAG with this tag and return its index.
    // Returns 0 if no appropriate JUMP_TAG match can be found.
    uint16_t get_index_of_jump_tag(const uint16_t tag) const;

    bool is_valid_index(const uint16_t index) const { return index < _cmd_total; }

#if AP_SDCARD_STORAGE_ENABLED
    bool failed_sdcard_storage(void) const {
        return _failed_sdcard_storage;
    }
#endif

#if HAL_LOGGING_ENABLED
    void set_log_start_mission_item_bit(uint32_t bit) { log_start_mission_item_bit = bit; }
#endif

private:
    static AP_Mission *_singleton;

    static AP_Mission_Storage _storage;
    static AP_Mission_Storage::Record pack_record(const Mission_Command &cmd);

    static bool stored_in_location(uint16_t id);

    // record of how many times a do-jump command has been run. The mission keeps one set of these
    // in _jump_tracking; look-aheads scan on a copy so the running mission is unaffected
    struct jump_tracking_struct {
        uint16_t index;                 // index of do-jump commands in mission
        int16_t num_times_run;          // number of times this jump command has been run
    };
    // a full set of jump counters: the live set is _jump_tracking, look-aheads scan on a private copy
    typedef jump_tracking_struct jump_tracking_array_t[AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS];

    struct {
        uint16_t age;   // a value of 0 means we have never seen a tag. Once a tag is seen, age will increment every time the mission index changes.
        uint16_t tag;   // most recent tag that was successfully jumped to. Only valid if age > 0
    } _jump_tag;

    struct Mission_Flags {
        mission_state state;
        bool nav_cmd_loaded;         // true if a "navigation" command has been loaded into _nav_cmd
        bool nav_cmd_follows_prev;   // true if _nav_cmd was started because the previous nav command completed or was skipped
        bool do_cmd_loaded;          // true if a "do"/"conditional" command has been loaded into _do_cmd
        bool do_cmd_all_done;        // true if all "do"/"conditional" commands have been completed (stops unnecessary searching through eeprom for do commands)
        bool in_landing_sequence;   // true if the mission has jumped to a landing
        bool resuming_mission;      // true if the mission is resuming and set false once the aircraft attains the interrupted WP
        bool in_return_path;        // true if the mission has passed a DO_RETURN_PATH_START waypoint either in the course of the mission or via a `jump_to_closest_mission_leg` call
        bool rejoining_return_path; // true while the current nav command is _rejoin.cmd, the virtual wp where the vehicle rejoins a return path leg
    } _flags;

    // mission WP resume history
    uint16_t _wp_index_history[AP_MISSION_MAX_WP_HISTORY]; // storing the nav_cmd index for the last 6 WPs

    ///
    /// private methods
    ///

    /// write_cmd_to_storage - write a command to storage
    ///     cmd.index is used to calculate the storage location
    ///     true is returned if successful
    bool write_cmd_to_storage(uint16_t index, const Mission_Command& cmd, bool replacing_rest = false);

    /// complete - mission is marked complete and clean-up performed including calling the mission_complete_fn
    void complete();

    bool verify_command(const Mission_Command& cmd);
    bool start_command(const Mission_Command& cmd);

    /// advance_current_nav_cmd - moves current nav command forward
    //      starting_index is used to set the index from which searching will begin, leave as 0 to search from the current navigation target
    ///     do command will also be loaded
    ///     accounts for do-jump commands
    //      returns true if command is advanced, false if failed (i.e. mission completed)
    bool advance_current_nav_cmd(uint16_t starting_index = 0);

    /// advance_current_do_cmd - moves current do command forward
    ///     accounts for do-jump commands
    ///     returns true if successfully advanced (can it ever be unsuccessful?)
    void advance_current_do_cmd();

    /// get_next_cmd - gets next command found at or after scan_index
    ///     returns true if found, false if not found (i.e. mission complete)
    ///     accounts for do_jump commands
    ///     scan_index is the caller's position in the mission, and is advanced by this function to
    ///     the command the scan should resume from, so that a scan continued through this function
    ///     follows jumps the same way the running mission does; unspecified on failure
    ///     jump_state holds the jump counters the scan resolves jumps against: pass _jump_tracking to
    ///     act on the running mission, or a private copy to look ahead without disturbing it.
    ///     A look-ahead on a private cursor is not taking the jumps it follows, so it does not
    ///     report them to the GCS either
    bool get_next_cmd(uint16_t &scan_index, Mission_Command& cmd, jump_tracking_array_t &jump_state);

    /// get_next_do_cmd - gets next "do" or "conditional" command after start_index
    ///     returns true if found, false if not found
    ///     stops and returns false if it hits another navigation command before it finds the first do or conditional command
    ///     accounts for do_jump commands, following them on a private copy of the jump counters so the running
    ///     mission's num_times_run is never changed (advance_current_nav_cmd is responsible for that)
    bool get_next_do_cmd(uint16_t start_index, Mission_Command& cmd);

    ///
    /// jump handling methods
    ///
    // init_jump_tracking - initialise jump_tracking variables
    void init_jump_tracking();

    /// get_jump_times_run - returns number of times the jump command has been run
    ///     return is signed to be consistent with do-jump cmd's repeat count which can be -1 (to signify to repeat forever)
    ///     jump_state holds the counters to read: _jump_tracking for the running mission, or a private copy
    int16_t get_jump_times_run(const Mission_Command& cmd, jump_tracking_array_t &jump_state);

    /// increment_jump_times_run - increments the recorded number of times the jump command has been run
    ///     jump_state holds the counters to advance: _jump_tracking for the running mission, or a private copy.
    ///     The jump is reported to the GCS only when the live counters are the ones being advanced
    void increment_jump_times_run(Mission_Command& cmd, jump_tracking_array_t &jump_state);

    /// check_eeprom_version - checks version of missions stored in eeprom matches this library
    bool check_eeprom_version();

    // set a known version and an empty mission in storage of an unknown format
    bool reinitialise_storage();

    // drop the wide-location marker from the version word when no such command remains.
    // Only at start up, when earlier writes have reached the medium.
    void update_wide_marker();

    // check if command is a landing type command.  Asside the obvious, MAV_CMD_DO_PARACHUTE is considered a type of landing
    bool is_landing_type_cmd(uint16_t id) const;

    // approximate the distance travelled to get to a landing.  DO_JUMP commands are observed in look forward.
    bool distance_to_landing(uint16_t index, float &tot_distance,Location current_loc);

    // Approximate the distance traveled to return to the mission path. DO_JUMP commands are observed in look forward.
    // Stop searching once reaching a landing or do-land-start
    // If the closest point is part way along a leg, rejoin_leg_start_index is the index of the leg's first wp and rejoin_loc is the point, otherwise rejoin_leg_start_index is AP_MISSION_CMD_INDEX_NONE
    bool distance_to_mission_leg(uint16_t index, uint16_t &search_remaining, float &rejoin_distance, uint16_t &rejoin_index, uint16_t &rejoin_leg_start_index, Location &rejoin_loc, const Location& current_loc);

    // calculate the point the given proportion along the leg from start to end, returns false if the leg can not be rejoined part way
    bool calc_rejoin_loc(const Location &start, const Mission_Command &end, const Vector3f &leg, float proportion, Location &rejoin_loc) const;

    // start the mission from a virtual wp at rejoin_loc on the leg from leg_start_index to leg_end_index
    bool start_return_path_rejoin(uint16_t leg_start_index, uint16_t leg_end_index, const Location &rejoin_loc);

    // calculate the location of a resume cmd wp
    bool calc_rewind_pos(Mission_Command& rewind_cmd);

    // update progress made in mission to store last position in the event of mission exit
    void update_exit_position(void);

    void on_mission_timestamp_change();

    /// sanity checks that the masked fields are not NaN's or infinite
    static MAV_MISSION_RESULT sanity_check_params(const mavlink_mission_item_int_t& packet);

    /// get_next_nav_cmd, following jumps on the supplied jump_state instead of a fresh private copy
    ///     jump_state is left advanced, so chained look-aheads can share one copy
    bool get_next_nav_cmd(uint16_t start_index, Mission_Command& cmd, jump_tracking_array_t &jump_state);

    /// check if the next nav command is a takeoff, skipping delays
    bool is_takeoff_next(uint16_t start_index);

    // pointer to main program functions
    mission_cmd_fn_t        _cmd_start_fn;  // pointer to function which will be called when a new command is started
    mission_cmd_fn_t        _cmd_verify_fn; // pointer to function which will be called repeatedly to ensure a command is progressing
    mission_complete_fn_t   _mission_complete_fn;   // pointer to function which will be called when mission completes

    // parameters
    AP_Int16                _cmd_total;  // total number of commands in the mission
    AP_UInt16               _options;    // bitmask options for missions, currently for mission clearing on reboot but can be expanded as required
    AP_Int8                 _restart;   // controls mission starting point when entering Auto mode (either restart from beginning of mission or resume from last command run)

    // internal variables
    bool                    _force_resume;  // when set true it forces mission to resume irrespective of MIS_RESTART param.
    // Distance to repeat on mission resume (m)
#if AP_MISSION_EXTENSIONS_ENABLED
    float _repeat_dist;
#else
    uint16_t _repeat_dist;
#endif
    struct Mission_Command  _nav_cmd;   // current "navigation" command.  It's position in the command list is held in _nav_cmd.index
    struct Mission_Command  _do_cmd;    // current "do" command.  It's position in the command list is held in _do_cmd.index
    struct Mission_Command  _resume_cmd;  // virtual wp command that is used to resume mission if the mission needs to be rewound on resume.
    // return path rejoin, valid while _flags.rejoining_return_path is set
    struct {
        Mission_Command cmd;        // virtual wp command at the point where the vehicle rejoins a return path leg
        uint16_t leg_end_index;     // leg end to continue to if the mission changes during the rejoin
        uint32_t change_time_ms;    // mission change time when the rejoin point was calculated
    } _rejoin;
    uint16_t                _prev_nav_cmd_id;       // id of the previous "navigation" command. (WAYPOINT, LOITER_TO_ALT, ect etc)
    uint16_t                _prev_nav_cmd_index;    // index of the previous "navigation" command.  Rarely used which is why we don't store the whole command
    uint16_t                _prev_nav_cmd_wp_index; // index of the previous "navigation" command that contains a waypoint.  Rarely used which is why we don't store the whole command
    Location         _exit_position;  // the position in the mission that the mission was exited

    // jump related variables
    jump_tracking_array_t   _jump_tracking;

    // last time that mission changed
    uint32_t _last_change_time_ms;
    uint32_t _last_change_time_prev_ms;

    // maximum number of commands that will fit in storage
    uint16_t _commands_max;
#if AP_MISSION_EXTENSIONS_ENABLED
    bool _inexact_reported;  // see reset_inexact_report()
#endif // AP_MISSION_EXTENSIONS_ENABLED

    bool _unknown_format;

#if AP_SDCARD_STORAGE_ENABLED
    bool _failed_sdcard_storage;
#endif

#if AP_MISSION_INDEX_ENABLED
    // what the mission contains, built by index_update()
    AP_Mission_Index _index;
    class IndexReader;
#else
    // memoisation of contains-relative:
    bool _contains_terrain_alt_items;  // true if the mission has terrain-relative items
    uint32_t _last_contains_relative_calculated_ms;  // will be equal to _last_change_time_ms if _contains_terrain_alt_items is up-to-date
    bool calculate_contains_terrain_alt_items(void) const;
#endif // AP_MISSION_INDEX_ENABLED

    // multi-thread support. This is static so it can be used from
    // const functions
    static HAL_Semaphore _rsem;

    // mission items common to all vehicles:
    bool start_command_do_aux_function(const AP_Mission::Mission_Command& cmd);
    bool start_command_do_gripper(const AP_Mission::Mission_Command& cmd);
    bool start_command_do_servorelayevents(const AP_Mission::Mission_Command& cmd);
    bool start_command_camera(const AP_Mission::Mission_Command& cmd);
    bool start_command_parachute(const AP_Mission::Mission_Command& cmd);
    bool command_do_set_repeat_dist(const AP_Mission::Mission_Command& cmd);

    bool start_command_do_sprayer(const AP_Mission::Mission_Command& cmd);
    bool start_command_do_scripting(const AP_Mission::Mission_Command& cmd);
    bool start_command_do_gimbal_manager_pitchyaw(const AP_Mission::Mission_Command& cmd);
    bool start_command_do_set_roi(const AP_Mission::Mission_Command &cmd);
    bool start_command_fence(const AP_Mission::Mission_Command& cmd);
#if AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
    bool start_command_do_set_roi_wpnext_offset(const AP_Mission::Mission_Command& cmd);
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED

    /*
      handle format conversion of storage format to allow us to update
      format to take advantage of new packing
     */
    void format_conversion(uint8_t tag_byte, const Mission_Command &cmd, PackedContent &packed_content) const;

#if HAL_LOGGING_ENABLED
    // if not -1, this bit in LOG_BITMASK specifies whether to log a message each time we start a command:
    uint32_t log_start_mission_item_bit = -1;
#endif
};

namespace AP
{
AP_Mission &mission();
};
