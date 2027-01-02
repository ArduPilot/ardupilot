#pragma once

#include <AP_Avoidance/AP_Avoidance.h>

#if AP_ADSB_AVOIDANCE_ENABLED

// Provide Plane-specific implementation of avoidance.  While most of
// the logic for doing the actual avoidance is present in
// AP_Avoidance, this class allows Plane to override base
// functionality - for example, not doing anything while landed.
class AP_Avoidance_Plane : public AP_Avoidance {
public:

    using AP_Avoidance::AP_Avoidance;

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Avoidance_Plane);

protected:
    // override avoidance handler
    MAV_COLLISION_ACTION handle_avoidance(const AP_Avoidance::Obstacle *obstacle, MAV_COLLISION_ACTION requested_action) override;

    // override recovery handler
    void handle_recovery(RecoveryAction recovery_action) override;

    // check flight mode is avoid_adsb
    bool check_flightmode(bool allow_mode_change);

    // get our height above terrain, if we should be following terrain
    bool get_terrain_following_height(float &height_m) const;

    // head for loc's altitude straight away
    void set_altitude_target(Location loc);

    // fly to loc, heading for its altitude straight away
    void set_altitude_WP(const Location &loc);

    // vertical avoidance handler
    bool handle_avoidance_vertical(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc);

    // horizontal avoidance handler
    bool handle_avoidance_horizontal(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc);

    // true while the target altitude is one to climb to, away from a threat
    bool climbing;

    // true if we were following terrain when avoidance began
    bool following_terrain;

    // control mode before avoidance began
    enum Mode::Number prev_control_mode_number = Mode::Number::RTL;
};

#endif  // AP_ADSB_AVOIDANCE_ENABLED
