#pragma once

#include "AC_Fence_config.h"

#if AP_FENCE_ENABLED

#include <inttypes.h>
#include <AP_Common/AP_Common.h>
#include <AP_Common/ExpandingString.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AC_Fence/AC_PolyFence_loader.h>

// bit masks for enabled fence types.  Used for TYPE parameter
#define AC_FENCE_TYPE_ALT_MAX                       1       // high alt fence which usually initiates an RTL
#define AC_FENCE_TYPE_CIRCLE                        2       // circular horizontal fence (usually initiates an RTL)
#define AC_FENCE_TYPE_POLYGON                       4       // polygon horizontal fence
#define AC_FENCE_TYPE_ALT_MIN                       8       // low alt fence which usually initiates an RTL
#define AC_FENCE_ARMING_FENCES  (AC_FENCE_TYPE_ALT_MAX | AC_FENCE_TYPE_CIRCLE | AC_FENCE_TYPE_POLYGON)
#define AC_FENCE_ALL_FENCES (AC_FENCE_ARMING_FENCES | AC_FENCE_TYPE_ALT_MIN)

// give up distance
#define AC_FENCE_GIVE_UP_DISTANCE                   100.0f  // distance outside the fence at which we should give up and just land.  Note: this is not used by library directly but is intended to be used by the main code

class AC_Fence
{
public:
    friend class AC_PolyFence_loader;

// valid actions should a fence be breached
    enum class Action {
        REPORT_ONLY          = 0, // report to GCS that boundary has been breached but take no further action
        RTL_AND_LAND         = 1, // return to launch and, if that fails, land
        ALWAYS_LAND          = 2, // always land
        SMART_RTL            = 3, // smartRTL, if that fails, RTL, and if that still fails, land
        BRAKE                = 4, // brake, if that fails, land
        SMART_RTL_OR_LAND    = 5, // SmartRTL, if that fails, Land
        GUIDED               = 6, // guided mode, with target waypoint as fence return point
        GUIDED_THROTTLE_PASS = 7, // guided mode, but pilot retains manual throttle control
        AUTOLAND_OR_RTL      = 8, // fixed wing autoland,if enabled, or RTL
        AUTO_RTL_OR_RTL      = 9, // Auto DO_RETURN_PATH_START/DO_LAND_START, if that fails, RTL, and if that still fails, land
    };

    enum class AutoEnable : uint8_t
    {
        ALWAYS_DISABLED = 0,
        ENABLE_ON_AUTO_TAKEOFF = 1, // enable on auto takeoff
        ENABLE_DISABLE_FLOOR_ONLY = 2,  // enable on takeoff but disable floor on landing
        ONLY_WHEN_ARMED = 3 // enable on arming
    };

    enum class MavlinkFenceActions : uint16_t
    {
        DISABLE_FENCE = 0,
        ENABLE_FENCE = 1,
        DISABLE_ALT_MIN_FENCE = 2
    };

    AC_Fence();

    /* Do not allow copies */
    CLASS_NO_COPY(AC_Fence);

    void init() {
        _poly_loader.init();
    }

    // get singleton instance
    static AC_Fence *get_singleton() { return _singleton; }

    /// enable - allows fence to be enabled/disabled.
    /// returns a bitmask of fences that were changed
    uint8_t enable(bool value, uint8_t fence_types, bool update_auto_mask = true);

    /// enable_configured - enable/disable the fence as a whole: whatever
    /// FENCE_TYPE holds now, and whatever it comes to hold while the fence
    /// stays enabled.  The command names every type and enable() masks it by
    /// the configuration, which is what an RC switch or a GCS enable means;
    /// passing the configured set instead would freeze the command to the
    /// types configured at the moment it arrived.
    /// returns a bitmask of fences that were changed
    uint8_t enable_configured(bool value) { return enable(value, AC_FENCE_ALL_FENCES, true); }

    /// auto_enabled - automaticaly enable/disable fence depending of flight status
    AutoEnable auto_enabled() const { return static_cast<AutoEnable>(_auto_enabled.get()); }

    /// enable_floor - allows fence floor to be enabled/disabled. Note this does not update the eeprom saved value
    void enable_floor();

    /// disable_floor - allows fence floor to be enabled/disabled. Note this does not update the eeprom saved value
    void disable_floor();

    /// auto_enable_fence_on_takeoff - auto enables the fence. Called after takeoff conditions met
    void auto_enable_fence_after_takeoff();

    /// auto_enable_fences_on_arming - auto enables all applicable fences on arming
    void auto_enable_fence_on_arming();

    /// auto_disable_fences_on_disarming - auto disables all applicable fences on disarming
    void auto_disable_fence_on_disarming();

    uint8_t get_auto_disable_fences(void) const;

    /// auto_enable_fence_floor - auto enables fence floor once desired altitude has been reached.
    bool auto_enable_fence_floor();

    /// enabled - returns whether fencing is enabled or not
    bool enabled() const { return _enabled_fences; }

    /// present - returns true if any of the provided types is present
    uint8_t present() const;

    /// get_enabled_fences - returns bitmask of enabled fences
    uint8_t get_enabled_fences() const;

    // should be called @10Hz to handle loading from eeprom
    void update();

    /// pre_arm_check - returns true if all pre-takeoff checks have completed successfully
    bool pre_arm_check(char *failure_msg, const uint8_t failure_msg_len) const;

    // used by AP_Arming for pre-arm checks
    bool terrain_database_required() const;

    ///
    /// methods to check we are within the boundaries and recover
    ///

    /// check - returns the fence type that has been breached (if any)
    /// disabled_fences can be used to disable fences for certain conditions (e.g. landing)
    uint8_t check(bool disable_auto_fence = false);

    // returns true if the location is within fence (used to reject waypoints outside the fence)
    bool check_location_within_fence(const class Location& loc);

    /// get_breaches - returns bit mask of the fence types that have been breached
    uint8_t get_breaches() const { return _breached_fences; }

    /// get_breach_time - returns time the fence was breached
    uint32_t get_breach_time() const { return _breach_time; }

    /// get_breach_count - returns number of times we have breached the fence
    uint16_t get_breach_count() const { return _breach_count; }

    /// get_breaches - returns bitmask of the fence types that have had their margins breached
    uint8_t get_margin_breaches() const { return _breached_fence_margins; }

    /// get_margin_breach_time - returns time the fence margin was breached
    uint32_t get_margin_breach_time() const { return _margin_breach_time; }

    /// get_breach_distance - returns maximum distance in meters outside
    /// of the given fences.  fence_type is a bitmask here.
    float get_breach_distance(uint8_t fence_type) const;

    /// get_breach_direction_NED - returns direction in meters outside/inside
    /// of the given fences.  fence_check_pos is the absolute position when the check was made.
    // fence_type is a bitmask.
    bool get_breach_direction_NED(uint8_t fence_type, Vector3f& direction, Location& fence_check_pos) const;

    /// get_action - getter for user requested action on limit breach
    Action get_action() const { return _action; }

#if AP_FENCE_BREACH_ACTIONS_ENABLED
    /// set_supported_breach_actions - the vehicle's bitmask of the
    /// MAVLink MAV_FENCE_ACTION values (bit n for value n) it can take
    void set_supported_breach_actions(uint16_t mask) { _supported_breach_actions = mask; }

    /// breach_action_supported - returns true if a polygon or circle
    /// fence area may carry this MAVLink MAV_FENCE_ACTION on this vehicle
    bool breach_action_supported(uint8_t action) const;

    /// get_breach_actions - the breach actions (MAVLink MAV_FENCE_ACTION
    /// values, AC_POLYFENCE_NUM_BREACH_ACTIONS of them, to be tried in
    /// order) of the fence whose breach check() last reported.
    /// MAV_FENCE_ACTION_DEFAULT means the FENCE_ACTION parameter.
    const uint8_t *get_breach_actions() const { return _breach_actions; }
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED

    /// breach_has_own_actions - returns true if the fence whose
    /// breach check() last reported has breach actions of its own
    bool breach_has_own_actions() const;

    /// breach_is_report_only - returns true if the last breach
    /// reported by check() only needs to be reported
    bool breach_is_report_only() const;

    /// new_area_breached - returns true if the last check() reported
    /// a further polygon or circle area breached while the polygon
    /// fence was already breached
    bool new_area_breached() const { return _new_area_breached; }

    /// get_relative_safe_alt_max_m - returns maximum safe altitude in relative frame
    float get_relative_safe_alt_max_m() const { return _safe_relhome_alt_max_m ; }

    /// get_relative_safe_alt_min_m - returns the minimum safe altitude in relative frame
    float get_relative_safe_alt_min_m() const { return _safe_relhome_alt_min_m ; }

    /// get_safe_alt_max_m - returns maximum safe altitude in alt max frame (i.e. alt_max - margin)
    float get_safe_alt_max_m() const { return _alt_max_m - _margin_m; }

    /// get_safe_alt_min_m - returns the minimum safe altitude in alt min frame (i.e. alt_min + margin)
    float get_safe_alt_min_m() const { return _alt_min_m + _margin_m; }

    /// get_safe_alt_max_m_and_frame - returns maximum safe altitude and its frame via references
    void get_safe_alt_max_m_and_frame(float &alt, uint8_t &frame) const {
        alt = _alt_max_m - _margin_m;
        frame = (uint8_t)_alt_max_type.get();
    }

    /// get_safe_alt_min_m_and_frame - returns minimum safe altitude and its frame via references
    void get_safe_alt_min_m_and_frame(float &alt, uint8_t &frame) const {
        alt = _alt_min_m + _margin_m;
        frame = (uint8_t)_alt_min_type.get();
    }

    /// get_radius_m - returns the fence radius in meters
    float get_radius_m() const { return _circle_radius_m.get(); }

    /// get_margin_ne_m - returns the horizontal fence margin in meters
    float get_margin_ne_m() const;

    /// get_return_rally - returns whether returning to fence return point or rally point
    uint8_t get_return_rally() const { return _ret_rally; }
    
    /// get_return_rally - returns whether returning to fence return point or rally point
    float get_return_altitude() const { return _ret_altitude; }

    /// get a user-friendly list of fences
    static void get_fence_names(uint8_t fences, ExpandingString& msg);

    // print a message about the fences to the GCS
    void print_fence_message(const char* msg, uint8_t fences) const;

    /// manual_recovery_start - caller indicates that pilot is re-taking manual control so fence should be disabled for 10 seconds
    ///     should be called whenever the pilot changes the flight mode
    ///     has no effect if no breaches have occurred
    void manual_recovery_start();

    // methods for mavlink SYS_STATUS message (send_sys_status)
    bool sys_status_present() const;
    bool sys_status_enabled() const;
    bool sys_status_failed() const;

    // distance in metres from the line segment (start_NE_cm, end_NE_cm) to the nearest
    // fence of each kind, or FLT_MAX if none is loaded. Positive while inside an
    // inclusion area or outside an exclusion one, negative once breached. Always
    // declared (never behind a build guard - AC_Fence.h is included far too broadly
    // for that to be safe, see AC_Fence.cpp); the definition is gated instead.
    float distance_line_to_home_inclusion(const Vector2f& start_NE_cm, const Vector2f &end_NE_cm) const;
    float distance_line_to_inclusion(const Vector2f &start_NE_cm, const Vector2f &end_NE_cm,
                                     AC_PolyFenceType &fence_type) const;
    float distance_line_to_circle_exclusion(const Vector2f &start_NE_cm, const Vector2f &end_NE_cm) const;
    float distance_line_to_polygon_exclusion(const Vector2f &start_NE_cm, const Vector2f &end_NE_cm) const;

    AC_PolyFence_loader &polyfence();
    const AC_PolyFence_loader &polyfence() const;

    enum class OPTIONS {
        DISABLE_MODE_CHANGE = 1U << 0,
        INCLUSION_UNION = 1U << 1,
        NOTIFY_MARGIN_BREACH = 1U << 2,
    };
    static bool option_enabled(OPTIONS opt, const AP_UInt16 &options) {
        return (options & uint16_t(opt)) != 0;
    }
    bool option_enabled(OPTIONS opt) const {
        return option_enabled(opt, _options);
    }

    static const struct AP_Param::GroupInfo var_info[];

#if AP_SDCARD_STORAGE_ENABLED
    bool failed_sdcard_storage(void) const {
        return _poly_loader.failed_sdcard_storage();
    }
#endif

    // get altitude in alt max frame
    bool get_alt_in_alt_max_frame_m(float &alt) const { return get_alt_in_frame_m(_alt_max_type, alt); }
    // get altitude in alt min frame
    bool get_alt_in_alt_min_frame_m(float &alt) const { return get_alt_in_frame_m(_alt_min_type, alt); }
    // get alt max frame
    Location::AltFrame get_alt_max_frame() const { return (Location::AltFrame)_alt_max_type.get(); }
    // get alt min frame
    Location::AltFrame get_alt_min_frame() const { return (Location::AltFrame)_alt_min_type.get(); }

private:
    static AC_Fence *_singleton;

    /// check_fence_alt_max - true if max alt fence has been newly breached
    bool check_fence_alt_max();

    /// check_fence_alt_min - true if min alt fence has been newly breached
    bool check_fence_alt_min();

    /// check_fence_polygon - true if polygon fence has been newly breached.
    /// hold is true during the pilot's manual recovery period.
    bool check_fence_polygon(bool hold);

    /// check_fence_circle - true if circle fence has been newly breached
    bool check_fence_circle();

    /// update safe alt min
    void update_safe_alt_min();

    /// record_breach - update breach bitmask, time and count
    void record_breach(uint8_t fence_type);

    /// clear_breach - update breach bitmask
    void clear_breach(uint8_t fence_type);

    /// record_margin_breach - update margin breach bitmask
    void record_margin_breach(uint8_t fence_type);

    /// clear_margin_breach - update margin breach bitmask
    void clear_margin_breach(uint8_t fence_type);

    /// retrieve the current NED position relative to home
    bool get_current_position_NED(Vector3f& currpos) const;

    // get altitude in the supplied frame
    bool get_alt_in_frame_m(Location::AltFrame alt_frame, float &alt) const;

    // additional checks for the different fence types:
    bool pre_arm_check_polygon(char *failure_msg, const uint8_t failure_msg_len) const;
    bool pre_arm_check_circle(char *failure_msg, const uint8_t failure_msg_len) const;
    bool pre_arm_check_alt(char *failure_msg, const uint8_t failure_msg_len) const;
    // fence floor is enabled
    bool floor_enabled() const { return _enabled_fences & AC_FENCE_TYPE_ALT_MIN; }

    // parameters
    uint8_t         _enabled_fences;    // fences that are currently enabled/disabled
    bool            _last_enabled;      // value of enabled last time we checked
    AP_Int8         _enabled;           // overall feature control
    AP_Int8         _auto_enabled;      // top level flag for auto enabling fence
    uint8_t         _last_auto_enabled; // value of auto_enabled last time we checked
    AP_UInt8        _configured_fences; // bit mask holding which fences are enabled
    uint8_t         _last_configured_fences; // value of _configured_fences last time we checked
    // the fence types commanded on - by MAV_CMD_DO_FENCE_ENABLE, an RC
    // switch, or an auto-enable - independent of what FENCE_TYPE holds.  The
    // three masks are distinct: _configured_fences is FENCE_TYPE itself, this
    // is the command alone, and _enabled_fences is what is actually enforced:
    // this set masked by the configuration, except that FENCE_ENABLE takes
    // precedence when FENCE_TYPE changes, so a type configured while it is set
    // is enforced even if the fence was disabled at runtime.  _enabled_fences
    // is not simply everything configured: a runtime disable empties it with
    // FENCE_ENABLE still set, and the floor stays out of it until its altitude
    // is reached.
    // The command cannot be recovered from _enabled_fences, because
    // de-configuring a type empties that mask without the fence having been
    // commanded off, and commanding one type off - the floor on landing, say -
    // must not stop the rest being enforced once they are configured again.
    uint8_t         _commanded_fences;
    AP_Enum<Action> _action;            // recovery action specified by user
    AP_Float        _alt_max_m;         // altitude upper limit in meters
    AP_Float        _alt_min_m;         // altitude lower limit in meters
    AP_Float        _circle_radius_m;   // circle fence radius in meters
    AP_Float        _margin_m;          // distance in meters that autopilot's should maintain from the fence to avoid a breach
    AP_Float        _margin_ne_m;       // distance in meters that autopilot's should maintain from the horizontal fence to avoid a breach
    AP_Int8         _total;             // number of polygon points saved in eeprom
    AP_Int8         _ret_rally;         // return to fence return point or rally point/home
    AP_Int16        _ret_altitude;      // return to this altitude
    AP_UInt16       _options;           // options bitmask, see OPTIONS enum
    AP_Float        _notify_freq;       // margin notification frequency
    AP_Enum<Location::AltFrame> _alt_max_type;  // altitude max frame type
    AP_Enum<Location::AltFrame> _alt_min_type;  // altitude min frame type

    // backup fences
    float           _alt_max_backup_m;          // backup altitude upper limit in meters used to refire the breach if the vehicle continues to move further away
    float           _alt_min_backup_m;          // backup altitude lower limit in meters used to refire the breach if the vehicle continues to move further away
    float           _circle_radius_backup_m;    // backup circle fence radius in meters used to refire the breach if the vehicle continues to move further away

    // breach distances - negative means distance to fence
    float           _alt_max_breach_distance_m; // distance above the altitude max
    float           _alt_min_breach_distance_m; // distance below the altitude min
    float           _circle_breach_distance_m;  // distance beyond the circular fence
    float           _polygon_breach_distance_m; // distance beyond the polygon fence
    Vector2f        _polygon_nearest_point;     // direction towards the polygon breach
#if AP_FENCE_BREACH_ACTIONS_ENABLED
    uint8_t         _polygon_breach_actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]; // actions of the polygon or circle area last breached
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    Vector2f        _circle_breach_direction;   // direction towards the circle breach
    Location        _last_fence_check_loc;      // position used in the last fence check
    bool            _last_fence_check_loc_valid;// whether the position determined in the last fence check was valid

    // other internal variables
    float           _home_distance_m;   // distance from home in meters (provided by main code)
    float           _fence_distance_m;  // distance to the nearest fence
    float           _safe_relhome_alt_max_m ;    // calculated safe alt max
    float           _safe_relhome_alt_min_m ;    // calculated safe alt min

    // breach information
    uint8_t         _breached_fences;       // bitmask holding the fence types that were breached (i.e. AC_FENCE_TYPE_ALT_MIN, AC_FENCE_TYPE_CIRCLE)
    uint8_t         _breached_fence_margins; // bitmask holding the fence types that have margin breaches (i.e. AC_FENCE_TYPE_ALT_MIN, AC_FENCE_TYPE_CIRCLE)
    uint32_t        _breach_time;           // time of last breach in milliseconds
    uint32_t        _margin_breach_time;    // time of last margin breach in milliseconds
    uint16_t        _breach_count;          // number of times we have breached the fence
    uint32_t _last_breach_notify_sent_ms;  // last time we sent a message about newly-breaching the fences
    uint32_t _last_margin_breach_notify_sent_ms;  // last time we sent a message about newly-breaching the fences

    uint32_t        _manual_recovery_start_ms;  // system time in milliseconds that pilot re-took manual control
    uint8_t         _manual_recovery_breaches;  // bitmask of new breaches held back during manual recovery

#if AP_FENCE_BREACH_ACTIONS_ENABLED
    uint16_t        _supported_breach_actions;  // bitmask of the MAV_FENCE_ACTION values the vehicle can take
    uint8_t         _breach_actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]; // actions for the last breach reported by check()
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    bool            _new_area_breached;         // true if the last check() reported a further area breached

    enum class MinAltState
    {
        DEFAULT = 0,
        MANUALLY_ENABLED,
        MANUALLY_DISABLED
    } _min_alt_state;
    

    AC_PolyFence_loader _poly_loader{_total, _options}; // polygon fence
};

namespace AP {
    AC_Fence *fence();
};

#endif // AP_FENCE_ENABLED
