#pragma once

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Situational awareness for ArduPilot

 - record a series of moving points in space which should be avoided
 - produce messages for GCS if a collision risk is detected

  Peter Barker, May 2016

  based on AP_ADSB,  Tom Pittenger, November 2015
*/

#include "AP_Avoidance_config.h"

#if AP_ADSB_AVOIDANCE_ENABLED

#include <AP_ADSB/AP_ADSB.h>

#define AP_AVOIDANCE_STATE_RECOVERY_TIME_MS                 2000    // we will not downgrade state any faster than this (2 seconds)

#define AP_AVOIDANCE_ESCAPE_TIME_SEC                        2       // vehicle runs from thread for 2 seconds

class AP_Avoidance {
public:

    // constructor
    AP_Avoidance(class AP_ADSB &adsb);

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Avoidance);

    // get singleton instance
    static AP_Avoidance *get_singleton() {
        return _singleton;
    }

    // F_RCVRY possible parameter values:
    enum class RecoveryAction {
        REMAIN_IN_AVOID_ADSB       = 0,
        RESUME_PREVIOUS_FLIGHTMODE = 1,
        RTL                        = 2,
        RESUME_IF_AUTO_ELSE_LOITER = 3,
    };

    // obstacle class to hold latest information for a known obstacles
    class Obstacle {
    public:
        MAV_COLLISION_SRC src;
        uint32_t src_id;
        uint32_t timestamp_ms;

#if AP_OA_SCRIPTING_ENABLED
        uint8_t  emitter_type;
        // millis() this contact first read faster than AVD_GND_SPD, continuously ever
        // since (reset to 0 the moment a fresh sample reads slow again; 0 also means "not
        // currently in a fast streak at all") - see is_parked()'s own comment for why a
        // single instantaneous fast sample is not trusted on its own to mean genuinely
        // moving.
        uint32_t fast_since_ms;
        // millis() this contact's reported lat/lng/alt last actually differed from the
        // previous sample (0 only before the very first sample is seen) - see
        // is_location_stale()'s own comment for why a position that stops changing, even
        // if messages keep arriving, cannot be trusted.
        uint32_t position_update_ms;
#endif // AP_OA_SCRIPTING_ENABLED
        Location _location;
        Vector3f _velocity_ned_ms;

        // fields relating to this being a threat.  These would be the reason to have a separate list of threats:
        MAV_COLLISION_THREAT_LEVEL threat_level;
        float closest_approach_ne_m; // metres
        float closest_approach_d_m; // metres
        float time_to_closest_approach_s; // seconds, 3D approach
        float distance_to_closest_approach_ned_m; // metres, 3D
        uint32_t last_gcs_report_time; // millis
    };


    // add obstacle to the list of known obstacles
    void add_obstacle(uint32_t obstacle_timestamp_ms,
                      const MAV_COLLISION_SRC src,
                      uint32_t src_id,
                      const Location &loc,
                      const Vector3f &vel_ned_ms
#if AP_OA_SCRIPTING_ENABLED
                      , const uint8_t emitter_type
#endif // AP_OA_SCRIPTING_ENABLED
                      );

    void add_obstacle(uint32_t obstacle_timestamp_ms,
                      const MAV_COLLISION_SRC src,
                      uint32_t src_id,
                      const Location &loc,
                      float cog,
                      float hspeed,
                      float vspeed
#if AP_OA_SCRIPTING_ENABLED
                      , uint8_t emitter_type
#endif // AP_OA_SCRIPTING_ENABLED
                      );

    // update should be called at 10hz or higher
    void update();

    // enable or disable avoidance
    void enable() { _enabled.set(true); };
    void disable() { _enabled.set(false); };

    // current overall threat level
    MAV_COLLISION_THREAT_LEVEL current_threat_level() const;

    // add obstacles into the Avoidance system from MAVLink messages
    void handle_msg(const mavlink_message_t &msg);

#if AP_OA_SCRIPTING_ENABLED
    // For AP_OAScripting to check for obstacles
    float get_obstacle_radius_m(uint8_t emitter_type) const;
    float get_obstacle_height_m(uint8_t emitter_type) const;
    // exclude_src_id, when has_exclude_src_id is true, skips one specific contact - used to
    // re-search for a DIFFERENT conflicting contact after the single-winner comparison below
    // picked one that a caller has since dismissed (e.g. a wide-radius aircraft that turned
    // out to be opening can otherwise mask a still-closing, smaller-radius drone on the same
    // tested path).
    float distance_to_obstacle(const Vector3f &start_NED_m, const Vector3f &end_NED_m,
                                Obstacle &avoid_obstacle,
                                bool has_exclude_src_id = false, uint32_t exclude_src_id = 0
                                ) const;
    float distance_to_aircraft(const Vector3f &vehicle_NED_m, const float lookahead_m, const float vertical_lookahead_m,
                                // return values
                                Obstacle &avoid_obstacle
                                ) const;

    // utility functions for classifying ADSB emmitter_type values
    static bool is_adsb_aircraft(uint8_t emitter_type) WARN_IF_UNUSED;
    static bool is_adsb_uav(uint8_t emitter_type) WARN_IF_UNUSED;
    // ADS-B surface (ground) vehicle categories - deliberately not avoided by an airborne vehicle
    static bool is_ground_vehicle(uint8_t emitter_type) WARN_IF_UNUSED;
    // true if this is a crewed-aircraft or UAV contact whose own altitude and groundspeed say
    // "parked/taxiing", regardless of what category it broadcasts as - real crewed aircraft
    // near a runway keep reporting an airborne emitter type even stationary on the ground, so
    // is_ground_vehicle() alone misses them. Excluded from the search entirely (not just
    // skipped after being picked as closest): its keep-out radius is often larger than a
    // genuinely airborne threat's, so leaving it in the candidate pool can let it win the
    // single-closest-obstacle search and mask a real one. Never true for a fixed-hazard type
    // like POINT_OBSTACLE: those are always stationary at ground level by design, and are
    // meant to be avoided regardless of reported speed.
    bool is_parked(const Obstacle &obstacle) const WARN_IF_UNUSED;

    // True if this contact's reported position (lat/lng/alt together) has not changed at
    // all for AVD_LOC_STALE_S, whether or not messages are still arriving - a live
    // GPS/EKF-sourced position always carries some sample-to-sample jitter, so an exact,
    // sustained repeat means the feed is not live tracking. Restricted to direct-MAVLink
    // (MAV_COLLISION_SRC_MAVLINK_GPS_GLOBAL_INT) contacts in the implementation below: that
    // is the only source whose position_update_ms is true arrival time, not a back-dated
    // embedded timestamp. Nothing about a stale contact can be trusted, so it is excluded
    // from avoidance entirely, the same way is_parked() is - not folded into is_parked()
    // itself since the two are independent reasons to distrust a contact, not a package deal.
    bool is_location_stale(const Obstacle &obstacle) const WARN_IF_UNUSED;
#endif // AP_OA_SCRIPTING_ENABLED

    // for holding parameters
    static const struct AP_Param::GroupInfo var_info[];


protected:

    // top level avoidance handler.  This calls the vehicle specific handle_avoidance with requested action
    void handle_avoidance_local(AP_Avoidance::Obstacle *threat);

    // avoid the most significant threat.  child classes must override this method
    // function returns the action that it is actually taking
    virtual MAV_COLLISION_ACTION handle_avoidance(const AP_Avoidance::Obstacle *obstacle, MAV_COLLISION_ACTION requested_action) = 0;

    // recover after all threats have cleared.  child classes must override this method
    // recovery_action is from F_RCVRY parameter
    virtual void handle_recovery(RecoveryAction recovery_action) = 0;

    uint32_t _last_state_change_ms = 0;
    MAV_COLLISION_THREAT_LEVEL _threat_level = MAV_COLLISION_THREAT_LEVEL_NONE;

    // gcs notification
    // specifies how long we should continue sending messages about a threat after it has cleared
    static const uint8_t _gcs_cleared_messages_duration = 5; // seconds
    uint32_t _gcs_cleared_messages_first_sent;

    void handle_threat_gcs_notify(AP_Avoidance::Obstacle *threat);

    AP_Avoidance::Obstacle *most_serious_threat();

    // returns an entry from the MAV_COLLISION_ACTION representative
    // of what the current avoidance handler is up to.
    MAV_COLLISION_ACTION mav_avoidance_action() { return _latest_action; }

    // get target destination that best gets vehicle away from the nearest obstacle
    bool get_destination_perpendicular(const AP_Avoidance::Obstacle *obstacle, Vector3f &newdest_neu, const float wp_speed_xy, const float wp_speed_z, const uint8_t _minimum_avoid_height) WARN_IF_UNUSED;

    // get unit vector away from the nearest obstacle
    bool get_vector_perpendicular(const AP_Avoidance::Obstacle *obstacle, Vector3f &vec_neu_unit) const WARN_IF_UNUSED;

    // helper functions to calculate destination to get us away from obstacle
    // Note: v1 is NED
    static Vector3f perpendicular_neu_m(const Location &p1, const Vector3f &v1, const Location &p2);

private:

    void send_collision_all(const AP_Avoidance::Obstacle &threat, MAV_COLLISION_ACTION behaviour) const;

    // constants
    static constexpr uint32_t MAX_OBSTACLE_AGE_MS = 5000;      // obstacles that have not been heard from for 5 seconds are removed from the list
    const static uint8_t _gcs_notify_interval = 1; // seconds

    // speed below which we will fly directly away from a threat
    // rather than perpendicular to its velocity:
    static constexpr uint8_t _low_velocity_threshold = 1; // meters/second

    // check to see if we are initialised (and possibly do initialisation)
    bool check_startup() WARN_IF_UNUSED;

    // initialize _obstacle_list
    void init();

    // free _obstacle_list
    void deinit();

    // get unique id for adsb
    uint32_t src_id_for_adsb_vehicle(const AP_ADSB::adsb_vehicle_t &vehicle) const;

    void check_for_threats();
    void update_threat_level(const Location &my_loc,
                             const Vector3f &my_vel,
                             AP_Avoidance::Obstacle &obstacle);

    // calls into the AP_ADSB library to retrieve vehicle data
    void get_adsb_samples();

    // returns true if the obstacle should be considered more of a
    // threat than the current most serious threat
    bool obstacle_is_more_serious_threat(const AP_Avoidance::Obstacle &obstacle) const WARN_IF_UNUSED;

    // internal variables
    AP_Avoidance::Obstacle *_obstacles;
    uint8_t _obstacles_allocated;
    uint8_t _obstacle_count;
    int8_t _current_most_serious_threat;
    MAV_COLLISION_ACTION _latest_action = MAV_COLLISION_ACTION_NONE;

    // external references
    class AP_ADSB &_adsb;

    // parameters
    AP_Int8     _enabled;
    AP_Int8     _obstacles_max;

    AP_Int8     _fail_action;
    AP_Int8     _fail_recovery;
    AP_Int8     _fail_time_horizon_s;
    AP_Int16    _fail_distance_ne_m;
    AP_Int16    _fail_distance_d_m;
    AP_Int16    _fail_altitude_min_m;

    AP_Int8     _warn_action;
    AP_Int8     _warn_time_horizon_s;
    AP_Float    _warn_distance_ne_m;
    AP_Float    _warn_distance_d_m;

#if AP_OA_SCRIPTING_ENABLED
    AP_Float    _well_clear_xy;
    AP_Float    _well_clear_z;
    AP_Float    _near_miss_xy;
    AP_Float    _near_miss_z;
    AP_Float    _uav_xy;
    AP_Float    _uav_z;
    AP_Float    _ground_alt_m;
    AP_Float    _ground_speed_ms;
    AP_Float    _ground_debounce_s;
    AP_Float    _location_stale_s;
#endif  // AP_OA_SCRIPTING_ENABLED
    // multi-thread support for avoidance
    mutable HAL_Semaphore _rsem;

    static AP_Avoidance *_singleton;
};

float closest_approach_NE_m(const Location &my_loc,
                          const Vector3f &my_vel,
                          const Location &obstacle_loc,
                          const Vector3f &obstacle_vel,
                          uint8_t time_horizon);

float closest_approach_D_m(const Location &my_loc,
                         const Vector3f &my_vel,
                         const Location &obstacle_loc,
                         const Vector3f &obstacle_vel,
                         uint8_t time_horizon);


namespace AP {
    AP_Avoidance *ap_avoidance();
};

#endif  // AP_ADSB_AVOIDANCE_ENABLED
