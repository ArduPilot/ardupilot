#pragma once

#include "Copter.h"
#include <AP_Math/chirp.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h> // TODO why is this needed if Copter.h includes this
#include <AP_HAL/Semaphores.h>

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
#include "afs_copter.h"
#endif

class Parameters;
class ParametersG2;

class GCS_Copter;

// object shared by both Guided and Auto for takeoff.
// position controller controls vehicle but the user can control the yaw.
class _AutoTakeoff {
public:
    void run();
    void start_m(float complete_alt_m, bool is_terrain_alt);
    bool get_completion_pos_ned_m(Vector3p& pos_ned_m);

    bool complete;          // true when takeoff is complete

private:
    // altitude above-ekf-origin below which auto takeoff does not control horizontal position
    bool no_nav_active;
    float no_nav_alt_m;

    // auto takeoff variables
    float complete_alt_m;          // completion altitude expressed in m above ekf origin or above terrain (depending upon auto_takeoff_terrain_alt)
    bool is_terrain_alt;            // true if altitudes are above terrain
    Vector3p complete_pos_ned_m;   // target takeoff position as offset from ekf origin in m
};

#if AC_PAYLOAD_PLACE_ENABLED
class PayloadPlace {
public:
    void run();
    void start_descent();
    bool verify();

    enum class State : uint8_t {
        FlyToLocation,
        Descent_Start,
        Descent,
        Release,
        Releasing,
        Delay,
        Ascent_Start,
        Ascent,
        Done,
    };

    // these are set by the Mission code:
    State state = State::Descent_Start; // records state of payload place
    float descent_max_m;

private:

    uint32_t descent_established_time_ms; // milliseconds
    uint32_t place_start_time_ms; // milliseconds
    uint32_t release_time_ms; // milliseconds
    float descent_thrust_level;
    float descent_start_altitude_m;
    float descent_speed_ms;
};
#endif

class Mode {
    friend class PayloadPlace;

public:

    // Auto Pilot Modes enumeration
    enum class Number : uint8_t {
        STABILIZE =     0,  // manual airframe angle with manual throttle
        ACRO =          1,  // manual body-frame angular rate with manual throttle
        ALT_HOLD =      2,  // manual airframe angle with automatic throttle
        AUTO =          3,  // fully automatic waypoint control using mission commands
        GUIDED =        4,  // fully automatic fly to coordinate or fly at velocity/direction using GCS immediate commands
        LOITER =        5,  // automatic horizontal acceleration with automatic throttle
        RTL =           6,  // automatic return to launching point
        CIRCLE =        7,  // automatic circular flight with automatic throttle
        LAND =          9,  // automatic landing with horizontal position control
        DRIFT =        11,  // semi-autonomous position, yaw and throttle control
        SPORT =        13,  // manual earth-frame angular rate control with manual throttle
        FLIP =         14,  // automatically flip the vehicle on the roll axis
        AUTOTUNE =     15,  // automatically tune the vehicle's roll and pitch gains
        POSHOLD =      16,  // automatic position hold with manual override, with automatic throttle
        BRAKE =        17,  // full-brake using inertial/GPS system, no pilot input
        THROW =        18,  // throw to launch mode using inertial/GPS system, no pilot input
        AVOID_ADSB =   19,  // automatic avoidance of obstacles in the macro scale - e.g. full-sized aircraft
        GUIDED_NOGPS = 20,  // guided mode but only accepts attitude and altitude
        SMART_RTL =    21,  // SMART_RTL returns to home by retracing its steps
        FLOWHOLD  =    22,  // FLOWHOLD holds position with optical flow without rangefinder
        FOLLOW    =    23,  // follow attempts to follow another vehicle or ground station
        ZIGZAG    =    24,  // ZIGZAG mode is able to fly in a zigzag manner with predefined point A and point B
        SYSTEMID  =    25,  // System ID mode produces automated system identification signals in the controllers
        AUTOROTATE =   26,  // Autonomous autorotation
        AUTO_RTL =     27,  // Auto RTL, this is not a true mode, AUTO will report as this mode if entered to perform a DO_LAND_START Landing sequence
        TURTLE =       28,  // Flip over after crash

        // Mode number 30 reserved for "offboard" for external/lua control.

        // Mode number 127 reserved for the "drone show mode" in the Skybrush
        // fork at https://github.com/skybrush-io/ardupilot
    };

    // constructor
    Mode(void);

    // do not allow copying
    CLASS_NO_COPY(Mode);

    friend class _AutoTakeoff;

    // returns a unique number specific to this mode
    virtual Number mode_number() const = 0;

    // child classes should override these methods
    virtual bool init(bool ignore_checks) {
        return true;
    }
    virtual void exit() {};
    virtual void run() = 0;
    virtual bool requires_position() const = 0;
    virtual bool has_manual_throttle() const = 0;
    virtual bool allows_arming(AP_Arming::Method method) const = 0;
    virtual bool is_autopilot() const = 0;
    virtual bool has_user_takeoff(bool must_navigate) const { return false; }
    virtual bool in_guided_mode() const { return false; }
    virtual bool logs_attitude() const { return false; }
    virtual bool allows_save_trim() const { return false; }
    virtual bool allows_auto_trim() const { return false; }
    virtual bool allows_autotune() const { return false; }
    virtual bool allows_flip() const { return false; }
    virtual bool crash_check_enabled() const { return true; }
    virtual bool move_vehicle_on_ekf_reset() const { return false; }

    // "no pilot input" here means eg. in RC failsafe
    virtual bool allows_entry_in_rc_failsafe() const { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    virtual AP_AdvancedFailsafe_Copter::control_mode afs_mode() const { return AP_AdvancedFailsafe_Copter::control_mode::AFS_STABILIZED; }
#endif

    // Return true if the throttle high arming check can be skipped when arming from GCS or Scripting
    virtual bool allows_GCS_or_SCR_arming_with_throttle_high() const { return false; }

#if FRAME_CONFIG == HELI_FRAME
    virtual bool allows_inverted() const { return false; };
#endif

    // return a string for this flightmode
    virtual const char *name() const = 0;
    virtual const char *name4() const = 0;

    bool do_user_takeoff_U_m(float takeoff_alt_m, bool must_navigate);
    virtual bool is_taking_off() const;
    static void takeoff_stop() { takeoff.stop(); }

    virtual bool is_landing() const { return false; }

    // true while the vehicle reads landed but is held or carried off the ground, so that it is not
    // reported to AHRS as on the ground
    virtual bool is_carried() const { return false; }

    // mode requires terrain to be present to be functional
    virtual bool requires_terrain_failsafe() const { return false; }

    // functions for reporting to GCS
    virtual bool get_nav_target(NavTarget &target) const { return false; }
    bool get_wp(Location &loc) const;
    virtual float wp_bearing_deg() const { return 0; }
    virtual float wp_distance_m() const { return 0.0f; }
    virtual float crosstrack_error_m() const { return 0.0f;}

    // functions to support MAV_CMD_DO_CHANGE_SPEED
    virtual bool set_speed_NE_ms(float speed_ne_ms) {return false;}
    virtual bool set_speed_up_ms(float speed_up_ms) {return false;}
    virtual bool set_speed_down_ms(float speed_down_ms) {return false;}

    virtual float get_alt_above_ground_m(void) const;

    // pilot input processing
    void get_pilot_desired_lean_angles_rad(float &roll_out_rad, float &pitch_out_rad, float angle_max_rad, float angle_limit_rad) const;
    float get_pilot_desired_yaw_rate_rads() const;
    Vector2f get_pilot_desired_velocity(float vel_max) const;
    float get_pilot_desired_throttle() const;

    // returns climb target_rate reduced to avoid obstacles and
    // altitude fence
    float get_avoidance_adjusted_climbrate_ms(float target_rate_ms);

    // send output to the motors, can be overridden by subclasses
    virtual void output_to_motors();

    // returns true if pilot's yaw input should be used to adjust vehicle's heading
    virtual bool use_pilot_yaw() const {return true; }

    // pause and resume a mode
    virtual bool pause() { return false; };
    virtual bool resume() { return false; };

    // handle situations where the vehicle is on the ground waiting for takeoff
    void make_safe_ground_handling(bool force_throttle_unlimited = false);

    // true if weathervaning is allowed in the current mode
#if WEATHERVANE_ENABLED
    virtual bool allows_weathervaning() const { return false; }
#endif

    // Return true if this mode is enabled, used by MAVLink available modes
    // For example flow hold mode requires optical flow to be enabled
    virtual bool enabled() const { return true; }

protected:

    // helper functions
    bool is_disarmed_or_landed() const;
    void zero_throttle_and_relax_ac(bool spool_up = false);
    void zero_throttle_and_hold_attitude();

    // Return stopping point as a location with above origin alt frame
    Location get_stopping_point() const;

    // functions to control normal landing.  pause_descent is true if vehicle should not descend
    void land_run_horizontal_control();
    void land_run_vertical_control(bool pause_descent = false);
    void land_run_horiz_and_vert_control(bool pause_descent = false) {
        land_run_horizontal_control();
        land_run_vertical_control(pause_descent);
    }

#if AC_PAYLOAD_PLACE_ENABLED
    // payload place flight behaviour:
    static PayloadPlace payload_place;
#endif

    // run normal or precision landing (if enabled)
    // pause_descent is true if vehicle should not descend
    void land_run_normal_or_precland(bool pause_descent = false);

#if AC_PRECLAND_ENABLED
    // Go towards a position commanded by prec land state machine in order to retry landing
    // The passed in location is expected to be NED and in meters
    void precland_retry_position(const Vector3p &retry_pos);

    // Run precland statemachine. This function should be called from any mode that wants to do precision landing.
    // This handles everything from prec landing, to prec landing failures, to retries and failsafe measures
    void precland_run();
#endif

    // return expected input throttle setting to hover:
    virtual float throttle_hover() const;

    // Alt_Hold based flight mode states used in Alt_Hold, Loiter, and Sport
    enum class AltHoldModeState {
        MotorStopped,
        Takeoff,
        Landed_Ground_Idle,
        Landed_Pre_Takeoff,
        Flying
    };
    AltHoldModeState get_alt_hold_state_D_ms(float target_climb_rate_ms);

    // Fills target from wp_nav, for the modes that navigate using it.
    // oa_destination selects the object-avoidance-adjusted destination.
    // Returns false if wp_nav holds no valid destination.
    bool get_wpnav_target(NavTarget &target, bool oa_destination) const;

    // convenience references to avoid code churn in conversion:
    Parameters &g;
    ParametersG2 &g2;
    AC_WPNav *&wp_nav;
    AC_Loiter *&loiter_nav;
    AC_PosControl *&pos_control;
    AP_AHRS &ahrs;
    AC_AttitudeControl *&attitude_control;
    MOTOR_CLASS *&motors;
    RC_Channel *&channel_roll;
    RC_Channel *&channel_pitch;
    RC_Channel *&channel_throttle;
    RC_Channel *&channel_yaw;
    float &G_Dt;

    // note that we support two entirely different automatic takeoffs:

    // "user-takeoff", which is available in modes such as ALT_HOLD
    // (see has_user_takeoff method).  "user-takeoff" is a simple
    // reach-altitude-based-on-pilot-input-or-parameter routine.

    // "auto-takeoff" is used by both Guided and Auto, and is
    // basically waypoint navigation with pilot yaw permitted.

    // user-takeoff support; takeoff state is shared across all mode instances
    class _TakeOff {
    public:
        void start_m(float alt_m);
        void stop();
        void do_pilot_takeoff_ms(float pilot_climb_rate_ms);
        bool triggered_ms(float target_climb_rate_ms) const;

        bool running() const { return _running; }
    private:
        bool _running;
        float take_off_start_alt_m;
        float take_off_complete_alt_m;
    };

    static _TakeOff takeoff;

    virtual bool do_user_takeoff_start_m(float takeoff_alt_m);

    static _AutoTakeoff auto_takeoff;

public:
    // Navigation Yaw control
    class AutoYaw {

    public:

        // Autopilot Yaw Mode enumeration
        enum class Mode {
            HOLD =             0,   // hold zero yaw rate
            LOOK_AT_NEXT_WP =  1,   // point towards next waypoint (no pilot input accepted)
            ROI =              2,   // point towards a location held in roi_ned_m (no pilot input accepted)
            FIXED =            3,   // point towards a particular angle (no pilot input accepted)
            LOOK_AHEAD =       4,   // point in the direction the copter is moving
            RESET_TO_ARMED_YAW = 5, // point towards heading at time motors were armed
            ANGLE_RATE =       6,   // turn at a specified rate from a starting angle
            RATE =             7,   // turn at a specified rate (held in auto_yaw_rate)
            CIRCLE =           8,   // use AC_Circle's provided yaw (used during Loiter-Turns commands)
            PILOT_RATE =       9,   // target rate from pilot stick
            WEATHERVANE =     10,   // yaw into wind
        };

        // mode(): current method of determining desired yaw:
        Mode mode() const { return _mode; }
        void set_mode_to_default(bool rtl);
        void set_mode(Mode new_mode);
        Mode default_mode(bool rtl) const;

        void set_rate_rad(float turn_rate_rads);

        // set_roi(...): set a "look at" location:
        void set_roi(const Location &roi_location);

        void set_fixed_yaw_rad(float angle_rad,
                               float turn_rate_rads,
                               int8_t direction,
                               bool relative_angle);

        void set_yaw_angle_and_rate_rad(float yaw_angle_rad, float yaw_rate_rads);

        void set_yaw_angle_offset_deg(const float yaw_angle_offset_deg);

        bool reached_fixed_yaw_target();

#if WEATHERVANE_ENABLED
        void update_weathervane(const float pilot_yaw_rads);
#endif

        AC_AttitudeControl::HeadingCommand get_heading();

    private:

        // yaw_rad(): main product of AutoYaw; the heading:
        float yaw_rad();

        // rate_rads(): desired yaw rate in radians/second:
        float rate_rads();

        // Returns the yaw angle (in radians) representing the direction of horizontal motion.
        float look_ahead_yaw_rad();

        float roi_yaw_rad() const;

        // auto flight mode's yaw mode
        Mode _mode = Mode::LOOK_AT_NEXT_WP;
        Mode _last_mode;

        // Yaw will point at this location if mode is set to Mode::ROI
        Vector3f roi_ned_m;

        // yaw used for YAW_FIXED yaw_mode
        float _fixed_yaw_offset_rad;

        // Radians/s we should turn
        float _fixed_yaw_slewrate_rads;

        // time of the last yaw update
        uint32_t _last_update_ms;

        // heading when in yaw_look_ahead_yaw
        float _look_ahead_yaw_rad;

        // turn heading (rad) and rate (rads) when auto_yaw_mode is set to AUTO_YAW_RATE
        float _yaw_angle_rad;
        float _yaw_rate_rads;
        float _pilot_yaw_rate_rads;
    };
    static AutoYaw auto_yaw;

    // pass-through functions to reduce code churn on conversion;
    // these are candidates for moving into the Mode base
    // class.

    // Returns the pilot's commanded climb rate in m/s.
    float get_pilot_desired_climb_rate_ms() const;

    // Returns the throttle level to maintain altitude (excluding takeoff boost).
    float get_non_takeoff_throttle() const;

    // Rotates roll/pitch pilot input if simple or super simple mode is active.
    void apply_simple_mode(float &roll, float &pitch) const;

    // Requests a mode change with the specified reason; returns true if accepted.
    bool set_mode(Mode::Number mode, ModeReason reason);

    // Sets the "land complete" state flag.
    void set_land_complete(bool b);

    // Returns a reference to the GCS interface for Copter.
    GCS_Copter &gcs() const;

    // Returns the pilot's maximum upward speed in m/s.
    float get_pilot_speed_up_ms() const;

    // Returns the pilot's maximum downward speed in m/s.
    float get_pilot_speed_dn_ms() const;

    // Returns the pilot's vertical acceleration limit in m/s^2.
    float get_pilot_accel_D_mss() const;
    // end pass-through functions
};


#if MODE_ACRO_ENABLED
class ModeAcro : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::ACRO; }

    enum class Trainer {
        OFF = 0,
        LEVELING = 1,
        LIMITED = 2,
    };

    enum class AcroOptions {
        AIR_MODE = 1 << 0,
        RATE_LOOP_ONLY = 1 << 1,
    };

    virtual void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool init(bool ignore_checks) override;
    void exit() override;
    // Called when air mode is enabled via AUX switch; prevents automatic reset to default air_mode state
    void air_mode_aux_changed();
    bool allows_flip() const override { return true; }
    bool crash_check_enabled() const override { return false; }
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    const char *name() const override { return "Acro"; }
    const char *name4() const override { return "ACRO"; }

    // get_pilot_desired_rates_rads - transform pilot's normalised roll pitch and yaw input into a desired lean angle rates
    // the function returns desired angle rates in radians-per-second
    void get_pilot_desired_rates_rads(float &roll_out_rads, float &pitch_out_rads, float &yaw_out_rads);

    float throttle_hover() const override;

private:
    bool disable_air_mode_reset;
};
#endif

#if FRAME_CONFIG == HELI_FRAME
class ModeAcro_Heli : public ModeAcro {

public:
    // inherit constructor
    using ModeAcro::Mode;

    bool init(bool ignore_checks) override;
    void run() override;
    void virtual_flybar( float &roll_out_rads, float &pitch_out_rads, float &yaw_out_rads, float pitch_leak, float roll_leak);

protected:
private:
};
#endif


class ModeAltHold : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::ALT_HOLD; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }
    bool allows_autotune() const override { return true; }
    bool allows_flip() const override { return true; }
    bool allows_auto_trim() const override { return true; }
    bool allows_save_trim() const override { return true; }
#if FRAME_CONFIG == HELI_FRAME
    bool allows_inverted() const override { return true; };
#endif
protected:

    const char *name() const override { return "Altitude Hold"; }
    const char *name4() const override { return "ALTH"; }

private:

};

#if MODE_AUTO_ENABLED
class ModeAuto : public Mode {

public:
    friend class PayloadPlace;  // in case wp_run is accidentally required

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return auto_RTL? Number::AUTO_RTL : Number::AUTO; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_position() const override;
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return true; }
    bool in_guided_mode() const override { return _mode == SubMode::NAV_GUIDED || _mode == SubMode::NAV_SCRIPT_TIME; }
#if FRAME_CONFIG == HELI_FRAME
    bool allows_inverted() const override { return true; };
#endif
    bool move_vehicle_on_ekf_reset() const override;

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // Return true if the throttle high arming check can be skipped when arming from GCS or Scripting
    bool allows_GCS_or_SCR_arming_with_throttle_high() const override { return true; }

    // Auto modes
    enum class SubMode : uint8_t {
        STARTING,       // initial submode; holds position until the mission dispatches the first navigation submode
        TAKEOFF,
        WP,
        LAND,
        RTL,
        CIRCLE_MOVE_TO_EDGE,
        CIRCLE,
        NAV_GUIDED,
        LOITER,
        LOITER_TO_ALT,
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
        NAV_PAYLOAD_PLACE,
#endif
        NAV_SCRIPT_TIME,
        NAV_ATTITUDE_TIME,
    };

    // set the auto submode (rechecks the EKF failsafe when leaving NAV_ATTITUDE_TIME)
    void set_submode(SubMode new_submode);

    // pause continue in auto mode
    bool pause() override;
    bool resume() override;
    bool paused() const;

    bool is_landing() const override;

    bool is_taking_off() const override;
    bool use_pilot_yaw() const override;

    bool set_speed_NE_ms(float speed_ne_ms) override;
    bool set_speed_up_ms(float speed_up_ms) override;
    bool set_speed_down_ms(float speed_down_ms) override;

    bool requires_terrain_failsafe() const override { return true; }

    // for GCS_MAVLink to call:
    bool do_guided(const AP_Mission::Mission_Command& cmd);

    // Go straight to landing sequence via DO_LAND_START, if succeeds pretend to be Auto RTL mode
    bool jump_to_landing_sequence_auto_RTL(ModeReason reason);

    // Join mission after DO_RETURN_PATH_START waypoint, if succeeds pretend to be Auto RTL mode
    bool return_path_start_auto_RTL(ModeReason reason);

    // Try join return path else do land start
    bool return_path_or_jump_to_landing_sequence_auto_RTL(ModeReason reason);

    // lua accessors for nav script time support
    bool nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4);
    void nav_script_time_done(uint16_t id);

    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&ModeAuto::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&ModeAuto::verify_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&ModeAuto::exit_mission, void)};

    // Mission change detector
    AP_Mission_ChangeDetector mis_change_detector;

    // true if weathervaning is allowed in auto
#if WEATHERVANE_ENABLED
    bool allows_weathervaning(void) const override;
#endif

    // Get height above ground, uses landing height if available
    float get_alt_above_ground_m() const override;

protected:

    const char *name() const override { return auto_RTL? "Auto RTL" : "Auto"; }
    const char *name4() const override { return auto_RTL? "ARTL" : "AUTO"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override { return wp_nav->crosstrack_error_m();}
    bool get_nav_target(NavTarget &target) const override;

private:

    enum class Option : int32_t {
        AllowArming                        = (1 << 0U),
        AllowTakeOffWithoutRaisingThrottle = (1 << 1U),
        IgnorePilotYaw                     = (1 << 2U),
        AllowWeatherVaning                 = (1 << 7U),
    };
    bool option_is_enabled(Option option) const;

    // Enter auto rtl pseudo mode
    bool enter_auto_rtl(ModeReason reason);

    bool start_command(const AP_Mission::Mission_Command& cmd);
    bool verify_command(const AP_Mission::Mission_Command& cmd);
    void exit_mission();

    bool check_for_mission_change();    // detect external changes to mission

    bool loiter_start();
    void rtl_start();
    void takeoff_start(const Location& dest_loc);
    bool wp_start(const Location& dest_loc, float arc_rad = 0.0f);
    void land_start();
    void circle_movetoedge_start(const Location &circle_center, float radius_m);
    void circle_start();
    void nav_guided_start();

    void takeoff_run();
    void wp_run();
    void land_run();
    void rtl_run();
    void nav_guided_run();
    void loiter_run();
    void loiter_to_alt_run();
    void nav_attitude_time_run();

    // get the Location portion of a command.  If the command's lat and lon and/or alt are zero the default_loc's lat,lon and/or alt are returned instead
    // returns false if the location cannot be determined which only happens if the terrain data is unavailable
    bool get_loc_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc, Location& loc) const WARN_IF_UNUSED;

    SubMode _mode = SubMode::STARTING;   // controls which auto controller is run

    // subtract position controller offsets from target location
    // should be used when the location will be used as a target for the position controller
    void subtract_pos_offsets(Location& target_loc) const;

    void do_takeoff(const AP_Mission::Mission_Command& cmd);
    void do_nav_wp(const AP_Mission::Mission_Command& cmd);
    bool set_next_wp(const AP_Mission::Mission_Command& current_cmd, const Location &default_loc);
    void do_land(const AP_Mission::Mission_Command& cmd);
    bool do_loiter_unlimited(const AP_Mission::Mission_Command& cmd);
    void do_circle(const AP_Mission::Mission_Command& cmd);
    void do_loiter_time(const AP_Mission::Mission_Command& cmd);
    void do_loiter_to_alt(const AP_Mission::Mission_Command& cmd);
    void do_spline_wp(const AP_Mission::Mission_Command& cmd);
    bool get_spline_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc, Location& dest_loc, Location& next_dest_loc, bool& next_dest_loc_is_spline);
#if AC_NAV_GUIDED
    void do_nav_guided_enable(const AP_Mission::Mission_Command& cmd);
    void do_guided_limits(const AP_Mission::Mission_Command& cmd);
#endif
    void do_nav_delay(const AP_Mission::Mission_Command& cmd);
    void do_wait_delay(const AP_Mission::Mission_Command& cmd);
    void do_within_distance(const AP_Mission::Mission_Command& cmd);
    void do_yaw(const AP_Mission::Mission_Command& cmd);
    void do_change_speed(const AP_Mission::Mission_Command& cmd);
    void do_set_home(const AP_Mission::Mission_Command& cmd);
    void do_roi(const AP_Mission::Mission_Command& cmd);
    void do_mount_control(const AP_Mission::Mission_Command& cmd);
#if HAL_PARACHUTE_ENABLED
    void do_parachute(const AP_Mission::Mission_Command& cmd);
#endif
#if AP_WINCH_ENABLED
    void do_winch(const AP_Mission::Mission_Command& cmd);
#endif
    void do_payload_place(const AP_Mission::Mission_Command& cmd);
    void do_RTL(void);
#if AP_EXTERNAL_BINDING_ENABLED
    void do_nav_script_time(const AP_Mission::Mission_Command& cmd);
#endif
    void do_nav_attitude_time(const AP_Mission::Mission_Command& cmd);

    bool verify_takeoff();
    bool verify_land();
    bool verify_payload_place();
    bool verify_loiter_unlimited();
    bool verify_loiter_time(const AP_Mission::Mission_Command& cmd);
    bool verify_loiter_to_alt() const;
    bool verify_RTL();
    bool verify_wait_delay();
    bool verify_within_distance();
    bool verify_yaw();
    bool verify_nav_wp(const AP_Mission::Mission_Command& cmd);
    bool verify_circle(const AP_Mission::Mission_Command& cmd);
    bool verify_spline_wp(const AP_Mission::Mission_Command& cmd);
#if AC_NAV_GUIDED
    bool verify_nav_guided_enable(const AP_Mission::Mission_Command& cmd);
#endif
    bool verify_nav_delay(const AP_Mission::Mission_Command& cmd);
#if AP_EXTERNAL_BINDING_ENABLED
    bool verify_nav_script_time();
#endif
    bool verify_nav_attitude_time(const AP_Mission::Mission_Command& cmd);

    // Loiter control
    uint16_t loiter_time_max;                // How long we should stay in Loiter Mode for mission scripting (time in seconds)
    uint32_t loiter_time;                    // How long have we been loitering - The start time in millis

    struct {
        bool reached_destination_xy : 1;
        bool loiter_start_done : 1;
        bool reached_alt : 1;
        float alt_error_m;
        float alt_m;
    } loiter_to_alt;

    // Delay the next navigation command
    uint32_t nav_delay_time_max_ms;  // used for delaying the navigation commands (eg land,takeoff etc.)
    uint32_t nav_delay_time_start_ms;

    // Delay Mission Scripting Command
    int32_t condition_value;  // used in condition commands (eg delay, change alt, etc.)
    uint32_t condition_start;

    // Land within Auto state
    enum class LandState {
        FlyToLocation = 0,
        Descending = 1
    };
    LandState land_state = LandState::FlyToLocation;

    bool waiting_to_start;  // true if waiting for vehicle to be armed or EKF origin before starting mission

    // True if we have entered AUTO to perform a DO_LAND_START landing sequence and we should report as AUTO RTL mode
    bool auto_RTL;

    // True while an Auto RTL request is repositioning the mission, used to reject nested Auto RTL requests
    bool auto_RTL_request_active;

#if AP_EXTERNAL_BINDING_ENABLED
    // nav_script_time command variables
    struct {
        bool done;          // true once lua script indicates it has completed
        uint16_t id;        // unique id to avoid race conditions between commands and lua scripts
        uint32_t start_ms;  // system time nav_script_time command was received (used for timeout)
        uint8_t command;    // command number provided by mission command
        uint8_t timeout_s;  // timeout (in seconds) provided by mission command
        float arg1;         // 1st argument provided by mission command
        float arg2;         // 2nd argument provided by mission command
        int16_t arg3;       // 3rd argument provided by mission command
        int16_t arg4;       // 4th argument provided by mission command
    } nav_scripting;
#endif

    // nav attitude time command variables
    struct {
        int16_t roll_deg;       // target roll angle in degrees.  provided by mission command
        int8_t pitch_deg;       // target pitch angle in degrees.  provided by mission command
        int16_t yaw_deg;        // target yaw angle in degrees.  provided by mission command
        float climb_rate_ms;    // climb rate in m/s. provided by mission command
        uint32_t start_ms;      // system time that nav attitude time command was received (used for timeout)
    } nav_attitude_time;

    // desired speeds
    struct {
        float xy;     // desired speed horizontally in m/s. 0 if unset
        float up;     // desired speed upwards in m/s. 0 if unset
        float down;   // desired speed downwards in m/s. 0 if unset
    } desired_speed_override_ms;

    // LOITER_TURNS state
    struct {
        float turns_signed;         // signed number of turns for the active LOITER_TURNS orbit (sign selects direction)
        float radius_m;             // commanded LOITER_TURNS radius (0 = panorama; circle_nav's get_radius_m() falls back to the parameter so cannot express zero)
        uint16_t turns_reported;    // number of whole orbit turns already announced to the GCS
        uint32_t panorama_start_ms; // time the radius-0 panorama started
        float panorama_rate_rads;   // yaw rate the radius-0 panorama was commanded at
    } circle;
};
#endif  // MODE_AUTO_ENABLED

#if AUTOTUNE_ENABLED
/*
  wrapper class for AC_AutoTune
 */

#if FRAME_CONFIG == HELI_FRAME
class AutoTune : public AC_AutoTune_Heli
#else
class AutoTune : public AC_AutoTune_Multi
#endif
{
public:
    bool init() override;
    void run() override;

protected:
    bool position_ok() override;
    float get_desired_climb_rate_ms(void) const override;
    void get_pilot_desired_rp_yrate_rad(float &des_roll_rad, float &des_pitch_rad, float &des_yaw_rate_rads) override;
    void init_z_limits() override;
#if HAL_LOGGING_ENABLED
    void log_pids() override;
#endif
};

class ModeAutoTune : public Mode {

    // ParametersG2 sets a pointer within our autotune object:
    friend class ParametersG2;

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::AUTOTUNE; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return false; }

    AutoTune autotune;

protected:

    const char *name() const override { return "Autotune"; }
    const char *name4() const override { return "ATUN"; }
};
#endif


class ModeBrake : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::BRAKE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

    void timeout_to_loiter_ms(uint32_t timeout_ms);

protected:

    const char *name() const override { return "Brake"; }
    const char *name4() const override { return "BRAK"; }

private:

    uint32_t _timeout_start;
    uint32_t _timeout_ms;

};


class ModeCircle : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::CIRCLE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

protected:

    const char *name() const override { return "Circle"; }
    const char *name4() const override { return "CIRC"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;

private:

    // Circle
    bool speed_changing = false;     // true when the roll stick is being held to facilitate stopping at 0 rate
};


class ModeDrift : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::DRIFT; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    const char *name() const override { return "Drift"; }
    const char *name4() const override { return "DRIF"; }

private:

    float get_throttle_assist(float vel_d_ms, float pilot_throttle_scaled);

};


class ModeFlip : public Mode {

public:
    // need a constructor
    ModeFlip(void);
    Number mode_number() const override { return Number::FLIP; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return false; }
    bool crash_check_enabled() const override { return false; }

    void abandon_flip();

    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "Flip"; }
    const char *name4() const override { return "FLIP"; }

private:

    Vector3f orig_attitude_euler_rad;   // original vehicle attitude before flip

    enum class FlipState : uint8_t {
        Start,
        Roll,
        Pitch_A,
        Pitch_B,
        Recover,
        Abandon
    };
    bool abandon_requested;
    FlipState _state;                   // current state of flip
    Mode::Number  orig_control_mode;    // flight mode when flip was initiated
    uint32_t start_time_ms;
    int8_t roll_dir;                    // roll direction (-1 = roll left, 1 = roll right)
    int8_t pitch_dir;                   // pitch direction (-1 = pitch forward, 1 = pitch back)
    AP_Float flip_rate_dps;              // rotational rate during flip

    bool input_is_high_magnitude(RC_Channel &input) const;
};


#if MODE_FLOWHOLD_ENABLED
/*
  class to support FLOWHOLD mode, which is a position hold mode using
  optical flow directly, avoiding the need for a rangefinder
 */

class ModeFlowHold : public Mode {
public:
    // need a constructor for parameters
    ModeFlowHold(void);
    Number mode_number() const override { return Number::FLOWHOLD; }

    bool init(bool ignore_checks) override;
    void run(void) override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }
    bool allows_flip() const override { return true; }

    // Return true if this mode is enabled, used by MAVLink available modes
    bool enabled() const override;

    static const struct AP_Param::GroupInfo var_info[];

protected:
    const char *name() const override { return "Flow Hold"; }
    const char *name4() const override { return "FHLD"; }

private:

    // FlowHold states
    enum FlowHoldModeState {
        FlowHold_MotorStopped,
        FlowHold_Takeoff,
        FlowHold_Flying,
        FlowHold_Landed
    };

    // calculate attitude from flow data
    void flow_to_angle(Vector2f &bf_angle);

    LowPassFilterConstDtVector2f flow_filter;

    bool flowhold_init(bool ignore_checks);
    void flowhold_run();
    void flowhold_flow_to_angle(Vector2f &bf_angles_rad, bool stick_input);
    void update_height_estimate(void);

    // minimum assumed height
    const float height_min_m = 0.1f;

    // maximum scaling height
    const float height_max = 3.0f;

    AP_Float flow_max;
    AC_PI_2D flow_pi_xy{0.2f, 0.3f, 3000, 5, 0.0025f};
    AP_Float flow_filter_hz;
    AP_Int8  flow_min_quality;
    AP_Int8  brake_rate_dps;

    float quality_filtered;

    uint8_t log_counter;
    bool limited;
    Vector2f xy_I;

    // accumulated INS delta velocity in north-east form since last flow update
    Vector2f delta_velocity_ne_ms;

    // last flow rate in radians/sec in north-east axis
    Vector2f last_flow_rate_rads;

    // timestamp of last flow data
    uint32_t last_flow_ms;

    float last_ins_height_m;
    float height_offset_m;

    // are we braking after pilot input?
    bool braking;

    // last time there was significant stick input
    uint32_t last_stick_input_ms;
};
#endif // MODE_FLOWHOLD_ENABLED


class ModeGuided : public Mode {

public:
#if AP_EXTERNAL_CONTROL_ENABLED
    friend class AP_ExternalControl_Copter;
#endif

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::GUIDED; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return true; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool in_guided_mode() const override { return true; }
    bool move_vehicle_on_ekf_reset() const override;

    bool requires_terrain_failsafe() const override { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // Return true if the throttle high arming check can be skipped when arming from GCS or Scripting
    bool allows_GCS_or_SCR_arming_with_throttle_high() const override { return true; }
    void set_angle(const Quaternion &attitude_quat, const Vector3f &ang_vel, float climb_rate_ms_or_thrust, bool use_thrust);

    void hold_position();
    bool set_pos_NED_m(const Vector3p& pos_ned_m, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool is_terrain_alt = false);
    bool set_destination(const Location& dest_loc, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);
    bool get_nav_target(NavTarget &target) const override;
    void set_accel_NED_mss(const Vector3f& accel_ned_mss, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    void set_vel_NED_ms(const Vector3f& vel_ned_ms, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    void set_vel_accel_NED_m(const Vector3f& vel_ned_ms, const Vector3f& accel_ned_mss, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    bool set_pos_vel_NED_m(const Vector3p& pos_ned_m, const Vector3f& vel_ned_ms, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);
    bool set_pos_vel_accel_NED_m(const Vector3p& pos_ned_m, const Vector3f& vel_ned_ms, const Vector3f& accel_ned_mss, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);

    // get position, velocity and acceleration targets
    const Vector3p& get_target_pos_NED_m() const;
    const Vector3f& get_target_vel_NED_ms() const;
    const Vector3f& get_target_accel_NED_mss() const;

    // returns true if GUIDED_OPTIONS param suggests SET_ATTITUDE_TARGET's "thrust" field should be interpreted as thrust instead of climb rate
    bool set_attitude_target_provides_thrust() const;
    bool stabilizing_pos_NE() const;
    bool stabilizing_vel_NE() const;
    bool use_wpnav_for_position_control() const;

    void limit_clear();
    void limit_init_time_and_pos();
    void limit_set(uint32_t timeout_ms, float alt_min_m, float alt_max_m, float horiz_max_m);
    bool limit_check();

    bool is_taking_off() const override;
    
    bool set_speed_NE_ms(float speed_ne_ms) override;
    bool set_speed_up_ms(float speed_up_ms) override;
    bool set_speed_down_ms(float speed_down_ms) override;

    // initialises position controller to implement take-off
    // takeoff_alt_m is interpreted as alt-above-home (in m) or alt-above-terrain if a rangefinder is available
    bool do_user_takeoff_start_m(float takeoff_alt_m) override;

    enum class SubMode {
        TakeOff,
        WP,
        Pos,
        PosVelAccel,
        VelAccel,
        Accel,
        Angle,
    };

    SubMode submode() const { return guided_mode; }

    void angle_control_start();
    void angle_control_run();

    // return guided mode timeout in milliseconds. Only used for velocity, acceleration, angle control, and angular rate control
    uint32_t get_timeout_ms() const;

    bool use_pilot_yaw() const override;

    // pause continue in guided mode
    bool pause() override;
    bool resume() override;

    // true if weathervaning is allowed in guided
#if WEATHERVANE_ENABLED
    bool allows_weathervaning(void) const override;
#endif

protected:

    const char *name() const override { return "Guided"; }
    const char *name4() const override { return "GUID"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override;

private:

    // enum for GUID_OPTIONS parameter
    enum class Option : uint32_t {
        AllowArmingFromTX   = (1U << 0),
        // this bit is still available, pilot yaw was mapped to bit 2 for symmetry with auto
        IgnorePilotYaw      = (1U << 2),
        SetAttitudeTarget_ThrustAsThrust = (1U << 3),
        DoNotStabilizePositionXY = (1U << 4),
        DoNotStabilizeVelocityXY = (1U << 5),
        WPNavUsedForPosControl = (1U << 6),
        AllowWeatherVaning = (1U << 7)
    };

    // returns true if the Guided-mode-option is set (see GUID_OPTIONS)
    bool option_is_enabled(Option option) const;

    // wp controller
    void wp_control_start();
    void wp_control_run();

    void pva_control_start();
    void pos_control_start();
    void accel_control_start();
    void velaccel_control_start();
    void posvelaccel_control_start();
    void takeoff_run();
    void pos_control_run();
    void accel_control_run();
    void velaccel_control_run();
    void pause_control_run();
    void posvelaccel_control_run();
    void set_yaw_state_rad(bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_angle);

    // returns the Pos and PosVelAccel position target as a Location.
    // Returns false if there is no EKF origin to convert it with.
    bool get_target_pos_loc(Location &loc) const;

    // controls which controller is run (pos or vel):
    SubMode guided_mode = SubMode::TakeOff;
     // used to send one time notification to ground station:
    bool send_notification;
    static bool takeoff_complete;      // true once takeoff has completed (used to trigger retracting of landing gear)

    // guided mode is paused or not
    bool _paused;
};

#if AP_EXTERNAL_BINDING_ENABLED
// Mode which behaves as guided with custom mode number and name
class ModeGuidedCustom : public ModeGuided {
public:
    // constructor registers custom number and names
    ModeGuidedCustom(const Number _number, const char* _full_name, const char* _short_name);

    bool init(bool ignore_checks) override;

    Number mode_number() const override { return number; }

    const char *name() const override { return full_name; }
    const char *name4() const override { return short_name; }

    // State object which can be edited by scripting
    AP_Vehicle::custom_mode_state state;

private:
    const Number number;
    const char* full_name;
    const char* short_name;
};
#endif

class ModeGuidedNoGPS : public ModeGuided {

public:
    // inherit constructor
    using ModeGuided::Mode;
    Number mode_number() const override { return Number::GUIDED_NOGPS; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool is_autopilot() const override { return true; }

protected:

    const char *name() const override { return "Guided No GPS"; }
    const char *name4() const override { return "GNGP"; }

private:

};


class ModeLand : public Mode {

public:
    // need a constructor for parameters
    ModeLand(void);
    Number mode_number() const override { return Number::LAND; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }
    bool is_landing() const override { return true; };

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    void do_not_use_GPS();

    // returns true if LAND mode is trying to control X/Y position
    bool controlling_position() const { return control_position; }

    void set_land_pause(bool new_value) { land_pause = new_value; }
    bool use_pilot_yaw() const override;

    // parameter accessors
    float get_land_speed_ms() const { return land_speed_ms.get(); }
    float get_land_speed_high_ms() const { return land_speed_high_ms.get(); }
    float get_land_alt_low_m() const { return land_alt_low_m.get(); }

    // convert parameters
    void convert_params();

    // mode specific parameter variable table
    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "Land"; }
    const char *name4() const override { return "LAND"; }

private:

    void gps_run();
    void nogps_run();

    bool control_position; // true if we are using an external reference to control position

    // parameters
    AP_Float land_speed_ms;
    AP_Float land_speed_high_ms;
    AP_Float land_alt_low_m;

    uint32_t land_start_time;
    bool land_pause;
};


class ModeLoiter : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::LOITER; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool allows_autotune() const override { return true; }
    bool allows_auto_trim() const override { return true; }

#if FRAME_CONFIG == HELI_FRAME
    bool allows_inverted() const override { return true; };
#endif

#if AC_PRECLAND_ENABLED
    void set_precision_loiter_enabled(bool value) { _precision_loiter_enabled = value; }
#endif

protected:

    const char *name() const override { return "Loiter"; }
    const char *name4() const override { return "LOIT"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override { return pos_control->crosstrack_error_m();}

#if AC_PRECLAND_ENABLED
    bool do_precision_loiter();
    void precision_loiter_xy();
#endif

private:

#if AC_PRECLAND_ENABLED
    bool _precision_loiter_enabled;
    bool _precision_loiter_active; // true if user has switched on prec loiter
#endif

};


class ModePosHold : public Mode {

public:
    // need a constructor for parameters
    ModePosHold(void);
    Number mode_number() const override { return Number::POSHOLD; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool allows_autotune() const override { return true; }
    bool allows_auto_trim() const override { return true; }

    // convert parameters
    void convert_params();

    // mode specific parameter variable table
    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "Position Hold"; }
    const char *name4() const override { return "PHLD"; }

private:

    // parameters
    AP_Float brake_angle_max_deg;   // max lean angle (in degrees) during braking

    void update_pilot_lean_angle_rad(float &lean_angle_filtered_rad, float &lean_angle_raw_rad);
    float mix_controls(float mix_ratio, float first_control, float second_control);
    void update_brake_angle_from_velocity(float &brake_angle_rad, float velocity_ms);
    void init_wind_comp_estimate();
    void update_wind_comp_estimate();
    void get_wind_comp_lean_angles_rad(float &roll_angle_rad, float &pitch_angle_rad);
    void roll_controller_to_pilot_override();
    void pitch_controller_to_pilot_override();

    enum class RPMode {
        PILOT_OVERRIDE=0,            // pilot is controlling this axis (i.e. roll or pitch)
        BRAKE,                       // this axis is braking towards zero
        BRAKE_READY_TO_LOITER,       // this axis has completed braking and is ready to enter loiter mode (both modes must be this value before moving to next stage)
        BRAKE_TO_LOITER,             // both vehicle's axis (roll and pitch) are transitioning from braking to loiter mode (braking and loiter controls are mixed)
        LOITER,                      // both vehicle axis are holding position
        CONTROLLER_TO_PILOT_OVERRIDE // pilot has input controls on this axis and this axis is transitioning to pilot override (other axis will transition to brake if no pilot input)
    };

    RPMode roll_mode;
    RPMode pitch_mode;

    // pilot input related variables
    float pilot_roll_rad;   // filtered roll lean angle commanded by the pilot. Slowly returns to zero when stick is released
    float pilot_pitch_rad;  // filtered pitch lean angle commanded by the pilot. Slowly returns to zero when stick is released


    // braking related variables
    struct {
        bool  time_updated_roll;                    // true if braking timeout (roll) has been re-estimated
        bool  time_updated_pitch;                   // true if braking timeout (pitch) has been re-estimated
        float gain;                                 // braking gain converting velocity (m/s) -> lean angle (rad)
        float roll_rad;                             // braking roll angle (rad)
        float pitch_rad;                            // braking pitch angle (rad)
        uint32_t start_time_roll_ms;                // time (ms) when braking on roll axis begins
        uint32_t start_time_pitch_ms;               // time (ms) when braking on pitch axis begins
        float angle_max_roll_rad;                   // peak roll angle (rad) during braking, used to detect vehicle flattening
        float angle_max_pitch_rad;                  // peak pitch angle (rad) during braking, used to detect vehicle flattening
        uint32_t loiter_transition_start_time_ms;   // time (ms) when transition from brake to loiter started
    } brake;

    // loiter transition timing (ms)
    uint32_t controller_to_pilot_start_time_roll_ms;    // time (ms) when transition from controller to pilot roll input began
    uint32_t controller_to_pilot_start_time_pitch_ms;   // time (ms) when transition from controller to pilot pitch input began

    // cached controller outputs for mix during transition (radians)
    float controller_final_roll_rad;    // final roll output (rad) from controller before transition to pilot input
    float controller_final_pitch_rad;   // final pitch output (rad) from controller before transition to pilot input

    // wind compensation related variables
    Vector2f wind_comp_ne_mss;              // earth-frame accel estimate (N,E), m/s^2, low-pass filtered
    float wind_comp_roll_rad;           // roll angle (rad) to counter wind
    float wind_comp_pitch_rad;          // pitch angle (rad) to counter wind
    uint32_t wind_comp_start_time_ms;   // time (ms) when wind compensation updates are started

    // final outputs (radians)
    float roll_rad;     // final roll angle sent to attitude controller
    float pitch_rad;    // final pitch angle sent to attitude controller
};


class ModeRTL : public Mode {

public:
    // need a constructor for parameters
    ModeRTL(void);
    Number mode_number() const override { return Number::RTL; }

    bool init(bool ignore_checks) override;
    void run() override {
        return run(true);
    }
    void run(bool disarm_on_land);

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

    bool requires_terrain_failsafe() const override { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // for reporting to GCS
    bool get_nav_target(NavTarget &target) const override;

    bool use_pilot_yaw() const override;

    bool set_speed_NE_ms(float speed_ne_ms) override;
    bool set_speed_up_ms(float speed_up_ms) override;
    bool set_speed_down_ms(float speed_down_ms) override;

    // RTL states
    enum class SubMode : uint8_t {
        STARTING,
        INITIAL_CLIMB,
        FLY_TO_RETURN_POINT,
        HOLD_AT_RETURN_POINT,
        FINAL_DESCENT,
        LAND
    };

    // true once RTL has completed its final stage: the final descent has reached
    // RTL_ALT_FINAL, or the vehicle has landed and spooled to ground idle;
    // used by ModeAuto::verify_RTL
    bool is_complete() const;

    virtual bool is_landing() const override;

    void restart_without_terrain();

    // enum for RTL_ALT_TYPE parameter
    enum class RTLAltType : int8_t {
        RELATIVE = 0,
        TERRAIN = 1
    };
    ModeRTL::RTLAltType get_alt_type() const;

    // parameter accessors
    float get_altitude_m() const { return altitude_m.get(); }
    float get_speed_ms() const { return speed_ms.get(); }
    float get_alt_final_m() const { return alt_final_m.get(); }
    float get_climb_min_m() const { return climb_min_m.get(); }

    // convert parameters
    void convert_params();

    // mode specific parameter variable table
    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "RTL"; }
    const char *name4() const override { return "RTL "; }

    // for reporting to GCS
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override { return wp_nav->crosstrack_error_m();}

    void descent_start();
    void descent_run();
    void land_start();
    void land_run(bool disarm_on_land);

    void set_descent_target_alt(uint32_t alt) { rtl_path.descent_target.alt = alt; }

private:

    // advance_state - move to the next stage when the current one is complete
    void advance_state();

    // set_submode - performs all normal stage changes; sets _state, clears _state_complete and runs the stage's entry init
    void set_submode(SubMode submode);

    void climb_start();
    bool return_start();
    bool run_wp_controllers();
    void climb_return_run();
    void hold_at_return_point_start();
    void hold_at_return_point_run();
    void build_path();
    void compute_return_target();

    // RTL parameters
    AP_Float altitude_m;
    AP_Float speed_ms;
    AP_Float alt_final_m;
    AP_Float climb_min_m;

    SubMode _state = SubMode::STARTING;
    bool _state_complete = false; // set to true if the current state is completed

    struct {
        Location origin_point;
        Location climb_target;
        Location return_target;
        Location descent_target;
        bool land;
    } rtl_path;

    // return target alt type
    enum class ReturnTargetAltType {
        RELATIVE = 0,
        RANGEFINDER = 1,
        TERRAINDATABASE = 2
    };

    // time the current stage was entered (set by set_submode); used by the hold timer
    uint32_t _stage_start_ms;

    bool terrain_following_allowed;

    // enum for RTL_OPTIONS parameter
    enum class Option : int32_t {
        // First pair of bits are still available, pilot yaw was mapped to bit 2 for symmetry with auto
        IgnorePilotYaw    = (1U << 2),
    };
    bool option_is_enabled(Option option) const;

};


class ModeSmartRTL : public ModeRTL {

public:
    // inherit constructor
    using ModeRTL::Mode;
    Number mode_number() const override { return Number::SMART_RTL; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

    void save_position();
    void exit() override;

    bool is_landing() const override;
    bool use_pilot_yaw() const override;

    // Return true if this mode is enabled, used by MAVLink available modes
    bool enabled() const override;

    // Safe RTL states
    enum class SubMode : uint8_t {
        WAIT_FOR_PATH_CLEANUP,
        PATH_FOLLOW,
        PRELAND_POSITION,
        DESCEND,
        LAND
    };

protected:

    const char *name() const override { return "Smart RTL"; }
    const char *name4() const override { return "SRTL"; }

    // for reporting to GCS
    bool get_nav_target(NavTarget &target) const override;
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override { return wp_nav->crosstrack_error_m();}

private:

    void set_submode(SubMode submode);
    void wait_cleanup_run();
    void path_follow_run();
    void pre_land_position_run();
    SubMode smart_rtl_state = SubMode::WAIT_FOR_PATH_CLEANUP;

    // keep track of how long we have failed to get another return
    // point while following our path home.  If we take too long we
    // may choose to land the vehicle.
    uint32_t path_follow_last_pop_fail_ms;

    // backup last popped point so that it can be restored to the path
    // if vehicle exits SmartRTL mode before reaching home. invalid if zero
    Vector3p dest_NED_backup;
};


class ModeSport : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::SPORT; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }

protected:

    const char *name() const override { return "Sport"; }
    const char *name4() const override { return "SPRT"; }

private:

};


class ModeStabilize : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::STABILIZE; }

    virtual void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool allows_save_trim() const override { return true; }
    bool allows_auto_trim() const override { return true; }
    bool allows_autotune() const override { return true; }
    bool allows_flip() const override { return true; }
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    const char *name() const override { return "Stabilize"; }
    const char *name4() const override { return "STAB"; }

private:

};

#if FRAME_CONFIG == HELI_FRAME
class ModeStabilize_Heli : public ModeStabilize {

public:
    // inherit constructor
    using ModeStabilize::Mode;

    bool init(bool ignore_checks) override;
    void run() override;

    bool allows_inverted() const override { return true; };

protected:

private:

};
#endif

class ModeSystemId : public Mode {

public:
    ModeSystemId(void);
    Number mode_number() const override { return Number::SYSTEMID; }

    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return false; }
    bool logs_attitude() const override { return true; }

    // Return true if this mode is enabled, used by MAVLink available modes
    bool enabled() const override;

    void set_magnitude(float input) { waveform_magnitude.set(input); }

    static const struct AP_Param::GroupInfo var_info[];

    Chirp chirp_input;

protected:

    const char *name() const override { return "SystemID"; }
    const char *name4() const override { return "SYSI"; }

private:

    void log_data() const;
    bool is_poscontrol_axis_type() const;

    enum class AxisType {
        NONE = 0,               // none
        INPUT_ROLL = 1,         // angle input roll axis is being excited
        INPUT_PITCH = 2,        // angle pitch axis is being excited
        INPUT_YAW = 3,          // angle yaw axis is being excited
        RECOVER_ROLL = 4,       // angle roll axis is being excited
        RECOVER_PITCH = 5,      // angle pitch axis is being excited
        RECOVER_YAW = 6,        // angle yaw axis is being excited
        RATE_ROLL = 7,          // rate roll axis is being excited
        RATE_PITCH = 8,         // rate pitch axis is being excited
        RATE_YAW = 9,           // rate yaw axis is being excited
        MIX_ROLL = 10,          // mixer roll axis is being excited
        MIX_PITCH = 11,         // mixer pitch axis is being excited
        MIX_YAW = 12,           // mixer pitch axis is being excited
        MIX_THROTTLE = 13,      // mixer throttle axis is being excited
        DISTURB_POS_LAT = 14,   // lateral body axis measured position is being excited
        DISTURB_POS_LONG = 15,  // longitudinal body axis measured position is being excited
        DISTURB_VEL_LAT = 16,   // lateral body axis measured velocity is being excited
        DISTURB_VEL_LONG = 17,  // longitudinal body axis measured velocity is being excited
        INPUT_VEL_LAT = 18,     // lateral body axis commanded velocity is being excited
        INPUT_VEL_LONG = 19,    // longitudinal body axis commanded velocity is being excited
    };

    AP_Int8 axis;               // Controls which axis are being excited. Set to non-zero to display other parameters
    AP_Float waveform_magnitude;// Magnitude of chirp waveform
    AP_Float frequency_start;   // Frequency at the start of the chirp
    AP_Float frequency_stop;    // Frequency at the end of the chirp
    AP_Float time_fade_in;      // Time to reach maximum amplitude of chirp
    AP_Float time_record;       // Time taken to complete the chirp waveform
    AP_Float time_fade_out;     // Time to reach zero amplitude after chirp finishes

    bool att_bf_feedforward;        // Setting of attitude_control->get_bf_feedforward
    float waveform_time;            // Time reference for waveform
    float waveform_sample;          // Current waveform sample
    float waveform_freq_rads;       // Instantaneous waveform frequency
    float time_const_freq;          // Time at constant frequency before chirp starts
    int8_t log_subsample;           // Subsample multiple for logging.
    Vector2f target_vel_ne_ms;      // target velocity for position controller modes
    Vector2p target_pos_ne_m;       // target position
    Vector2f input_vel_last_ne_ms;  // last cycle input velocity
    // System ID states
    enum class SystemIDModeState {
        SYSTEMID_STATE_STOPPED,
        SYSTEMID_STATE_TESTING
    } systemid_state;
};

class ModeThrow : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::THROW; }

    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;

    bool requires_position() const override;
    bool has_manual_throttle() const override { return false; }
    // carried, the vehicle reads landed but has not landed, so disarm on landing must not disarm it
    bool allows_arming(AP_Arming::Method method) const override { return method != AP_Arming::Method::LANDING || !is_carried(); }
    bool is_autopilot() const override { return false; }
    // held in the hand or under a carrier from arming until the throw or drop is detected
    bool is_carried() const override { return stage == Throw_Detecting; }

    // Throw types
    enum class ThrowType {
        Upward = 0,
        Drop = 1
    };

    enum class PreThrowMotorState {
        STOPPED = 0,
        RUNNING = 1,
    };

    // Yaw target for the Uprighting stage.
    enum class ThrowYawType : uint8_t {
        None = 0,                // hold current yaw (default)
        ThrowDirection = 1,      // face the direction of travel at release
        ReverseThrowDirection = 2,  // face 180deg from the direction of travel
        Absolute = 3,            // face the heading set by THROW_YAW_DEG
    };

    // Which source in throw_dir_finalise_target_yaw() supplied the yaw
    // target.  Logged in THRO (YSrc) so post-flight analysis can tell a
    // direction-determination error from dead-reckoning drift.
    enum class ThrowYawSource : uint8_t {
        None = 0,            // no target (disabled, or no source available)
        ImuDirection = 1,    // IMU-integrated direction of travel
        EntryVelocity = 2,   // EKF NED velocity at mode entry
        EntryYaw = 3,        // EKF yaw at mode entry (stationary fallback)
        Absolute = 4,        // THROW_YAW_DEG
    };

protected:

    const char *name() const override { return "Throw"; }
    const char *name4() const override { return "THRW"; }

private:

    void throw_setup();
    bool throw_detected();
    bool throw_in_freefall() const;
    bool throw_still_falling() const;
    void throw_dir_reset();
    void throw_dir_update();
    bool throw_dir_finalise_target_yaw();
    bool throw_uprighting_complete() const;
    bool throw_drop_distance_reached() const;
    bool throw_position_good() const;
    bool throw_height_good() const;
    bool throw_velocity_good() const;
    bool throw_vertical_settled() const;
    void throw_update_flow_check();
    bool throw_flow_agrees() const;
    void throw_reset_flow_check();
    void throw_flow_check_follow_source_set();
    bool throw_attitude_good() const;
    void throw_do_nextmode_handoff();
    void throw_set_completion_sources();
    bool restore_source_set();
    bool throw_select_source_set(uint8_t source_set);
    Mode *nextmode() const;
    bool nextmode_requires_position() const;
    void throw_apply_yaw_align(const Vector3f& thrust_vector);
    bool throw_yaw_converged() const;
    bool throw_yaw_align_done() const;
    void throw_follow_yaw_reset();
    void throw_follow_height_reset();

    // Throw stages
    enum ThrowModeStage {
        Throw_Disarmed,
        Throw_Detecting,
        Throw_Wait_Throttle_Unlimited,
        Throw_Uprighting,
        Throw_HgtStabilise,
        Throw_PosHold,
    };

    ThrowModeStage stage = Throw_Disarmed;
    ThrowModeStage prev_stage = Throw_Disarmed;
    uint32_t last_log_ms;
    bool nextmode_attempted;
    bool completion_started;        // true once the handoff has given its warnings
    bool completion_sources_set;    // true once the source set the vehicle flies on after the throw is set
    uint32_t nextmode_wait_start_ms; // system time the handoff started waiting for a position, 0 if not waiting
    uint32_t srcset_change_ms;      // system time the throw changed to the source set it completes on, 0 if it did not
    bool xy_controller_active;      // true when XY position controller was initialised
    bool xy_hold_had_position;      // true once PosHold has held a horizontal position
    bool source_set_switched;       // true if init() switched the EKF source set and exit() may restore it
    uint8_t saved_source_set;       // EKF source set active before init() switched it for the throw phase
    uint8_t throw_source_set;       // EKF source set init() switched to for the throw phase
    uint32_t free_fall_start_ms;    // system time free fall was detected
    float free_fall_start_vel_u_ms;     // vertical velocity when free fall was detected
    uint32_t uprighting_start_ms;     // system time uprighting stage was entered
    uint32_t hgt_stabilise_start_ms;  // system time height stabilise stage was entered
    uint32_t vel_good_start_ms;       // start of the current run of throw_velocity_good(), 0 if none
    bool flow_check_active;           // the source set takes its horizontal velocity from the flow and its position from no GPS
    float flow_nis_avg;               // average normalised innovation squared of both flow axes, from the last source set change
    uint8_t flow_check_source_set;    // the source set flow_nis_avg was started again for
    ThrowModeStage last_msg_stage;    // stage the last stage message was sent for
    uint32_t drop_confirm_start_ms; // system time drop conditions first sustained
    float drop_release_alt_m;       // EKF altitude (z-up, m) when freefall conditions first met
    float drop_confirm_start_vel_u_ms;  // vertical velocity when drop conditions first sustained
    bool drop_confirm_spun;         // true once the open window has let a sample in only on the spin allowance
    uint32_t spoolup_start_ms;      // system time the spool-up stage was entered
    float spoolup_start_vel_u_ms;   // vertical velocity when the spool-up stage was entered
    uint32_t yaw_align_start_ms;    // system time YawAlign stage was entered
    uint32_t yaw_align_timeout_ms;  // adaptive align timeout, sized to the rotation at HgtStabilise entry
    bool yaw_align_locked;          // true once current yaw entered the catch window and absolute target was engaged

    // Throw direction sources, in the order they are tried at the freefall
    // transition: IMU integration through the throw, then the EKF velocity at
    // entry (for a moving carrier), then the EKF yaw at entry (stationary).
    bool throw_entry_vel_valid;        // EKF NED velocity captured at init()
    Vector2f throw_entry_vel_ne_ms;
    bool throw_entry_yaw_valid;        // EKF yaw captured at init()
    float throw_entry_yaw_rad;
    Quaternion throw_dir_q;            // body-to-pseudo-earth, gyro-propagated
    Vector2f throw_dir_vel_ne_ms;      // pseudo-earth horizontal velocity
    bool throw_dir_q_valid;            // true if q has been initialised from gravity
    bool throw_dir_anchor_yaw_valid;   // EKF yaw at most recent held-still reset
    float throw_dir_anchor_yaw_rad;
    uint32_t throw_dir_last_us;        // timestamp of last integration step
    bool throw_target_yaw_valid;       // true if target_yaw_rad is set
    float throw_target_yaw_rad;        // captured at freefall transition for Uprighting
    ThrowYawSource throw_yaw_source;   // which source set target_yaw_rad (logged in THRO)
    uint16_t yaw_reset_count;          // AHRS yaw reset count the headings above were last turned for
    float yaw_prev_rad;                // AHRS yaw the last loop, which a reset's size is measured from
    uint16_t pos_d_reset_count;        // AHRS height reset count drop_release_alt_m was last moved for
    float pos_d_prev_m;                // AHRS down position from the origin the last loop, which a height reset's size is measured from
};

#if MODE_TURTLE_ENABLED
class ModeTurtle : public Mode {

public:
    // inherit constructors
    using Mode::Mode;
    Number mode_number() const override { return Number::TURTLE; }

    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return false; }
    void change_motor_direction(bool reverse);
    void output_to_motors() override;
    bool allows_entry_in_rc_failsafe() const override { return false; }

    // Return true if this mode is enabled, used by MAVLink available modes
    bool enabled() const override;

protected:
    const char *name() const override { return "Turtle"; }
    const char *name4() const override { return "TRTL"; }

private:
    void arm_motors();
    void disarm_motors();

    float motors_output;
    Vector2f motors_input;
    uint32_t last_throttle_warning_output_ms;

    // Semaphore to protect the motors from the arming state
    HAL_Semaphore msem;
    bool shutdown;
};
#endif

// modes below rely on Guided mode so must be declared at the end (instead of in alphabetical order)

#if AP_ADSB_AVOIDANCE_ENABLED
class ModeAvoidADSB : public ModeGuided {

public:
    // inherit constructor
    using ModeGuided::Mode;
    Number mode_number() const override { return Number::AVOID_ADSB; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

    bool set_velocity_NEU_ms(const Vector3f& velocity_neu_ms);

protected:

    const char *name() const override { return "Avoid ADSB"; }
    const char *name4() const override { return "AVOI"; }

private:

};
#endif  // AP_ADSB_AVOIDANCE_ENABLED

#if MODE_FOLLOW_ENABLED
class ModeFollow : public Mode {

public:

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::FOLLOW; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

    // Return true if this mode is enabled, used by MAVLink available modes
    bool enabled() const override;

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    bool set_speed_NE_ms(float speed_ne_ms) override;
    bool set_speed_up_ms(float speed_up_ms) override;
    bool set_speed_down_ms(float speed_down_ms) override;

protected:

    const char *name() const override { return "Follow"; }
    const char *name4() const override { return "FOLL"; }

    // for reporting to GCS
    bool get_nav_target(NavTarget &target) const override;
    float  wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override { return pos_control->crosstrack_error_m(); }

    uint32_t last_log_ms;   // system time of last time desired velocity was logging
};
#endif

class ModeZigZag : public Mode {        

public:
    ModeZigZag(void);

    // Inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::ZIGZAG; }

    enum class Destination : uint8_t {
        A,  // Destination A
        B,  // Destination B
    };

    enum class Direction : uint8_t {
        FORWARD,        // moving forward from the yaw direction
        RIGHT,          // moving right from the yaw direction
        BACKWARD,       // moving backward from the yaw direction
        LEFT,           // moving left from the yaw direction
    } zigzag_direction;

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    // auto control methods.  copter flies grid pattern
    void run_auto();
    void suspend_auto();
    void init_auto();

    bool requires_position() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; }
    bool is_autopilot() const override { return true; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }

    // save current position as A or B.  If both A and B have been saved move to the one specified
    void save_or_move_to_destination(Destination ab_dest);

    // return manual control to the pilot
    void return_to_manual_control(bool maintain_target);

    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "ZigZag"; }
    const char *name4() const override { return "ZIGZ"; }
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error_m() const override;

private:

    void auto_control();
    void manual_control();
    bool reached_destination();
    bool calculate_next_dest_m(Destination ab_dest, bool use_wpnav_alt, Vector3p& next_dest, bool& is_terrain_alt) const;
    void spray(bool b);
    bool calculate_side_dest_m(Vector3p& next_dest_ned_m, bool& is_terrain_alt) const;
    void move_to_side();

    Vector2p dest_A_ne_m;    // in NE frame in m relative to ekf origin
    Vector2p dest_B_ne_m;    // in NE frame in m relative to ekf origin
    Vector3p current_dest_ned_m; // current target destination (use for resume after suspending)
    bool current_is_terr_alt;

    // parameters
    AP_Int8  _auto_enabled;    // top level enable/disable control
#if HAL_SPRAYER_ENABLED
    AP_Int8  _spray_enabled;   // auto spray enable/disable
#endif
    AP_Int8  _wp_delay_s;      // delay for zigzag waypoint
    AP_Float _side_dist_m;     // sideways distance
    AP_Int8  _direction;       // sideways direction
    AP_Int16 _line_num;        // total number of lines

    enum ZigZagState {
        STORING_POINTS, // storing points A and B, pilot has manual control
        AUTO,           // after A and B defined, pilot toggle the switch from one side to the other, vehicle flies autonomously
        MANUAL_REGAIN   // pilot toggle the switch to middle position, has manual control
    } stage;

    enum AutoState {
        MANUAL,         // not in ZigZag Auto
        AB_MOVING,      // moving from A to B or from B to A
        SIDEWAYS,       // moving to sideways
    } auto_stage;

    uint32_t reach_wp_time_ms = 0;  // time since vehicle reached destination (or zero if not yet reached)
    Destination ab_dest_stored;     // store the current destination
    bool is_auto;                   // enable zigzag auto feature which is automate both AB and sideways
    uint16_t line_count = 0;        // current line number
    int16_t line_num = 0;           // target line number
    bool is_suspended;              // true if zigzag auto is suspended
};

#if MODE_AUTOROTATE_ENABLED
class ModeAutorotate : public Mode {

public:

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::AUTOROTATE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool is_autopilot() const override { return true; }
    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };

    static const struct AP_Param::GroupInfo  var_info[];

protected:

    const char *name() const override { return "Autorotate"; }
    const char *name4() const override { return "AROT"; }

private:

    uint32_t _entry_time_start_ms;  // time remaining until entry phase moves on to glide phase
    uint32_t _last_logged_ms;       // used for timing slow rate autorotation log

    enum class Phase {
        ENTRY_INIT,
        ENTRY,
        GLIDE_INIT,
        GLIDE,
        FLARE_INIT,
        FLARE,
        TOUCH_DOWN_INIT,
        TOUCH_DOWN,
        LANDED_INIT,
        LANDED,
    } current_phase;

};
#endif
