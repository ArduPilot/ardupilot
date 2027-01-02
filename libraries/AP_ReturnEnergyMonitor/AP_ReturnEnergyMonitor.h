#pragma once

#include "AP_ReturnEnergyMonitor_config.h"

#if AP_RETURN_ENERGY_MONITOR_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_Param/AP_Param.h>

/*
  Return energy monitor.  Estimates the energy needed to return to
  home or a rally point and land, compares it with the energy left in
  the battery, and warns the pilot as the margin closes.  Advisory
  only: it never changes mode.

  The vehicle supplies its flight state at each update, so the
  estimate does not depend on any one vehicle type.
 */
class AP_ReturnEnergyMonitor {
public:
    AP_ReturnEnergyMonitor();

    CLASS_NO_COPY(AP_ReturnEnergyMonitor);

    static AP_ReturnEnergyMonitor *get_singleton(void) {
        return _singleton;
    }

    static const struct AP_Param::GroupInfo var_info[];

    // how the vehicle is being held in the air
    enum class FlightType : uint8_t {
        HOVER,          // lift from rotors, e.g. quadplane VTOL flight
        TRANSITION,     // quadplane transition, airbrake or assisted fixed-wing flight
        FIXED_WING,     // wing-borne flight
    };

    // flight state supplied by the vehicle at each update.
    // TODO: Copter would always report HOVER and a hover return, with
    // the WPNAV/RTL speed as the hover return speed, its climb to
    // RTL_ALT as the hover return climb and RTL_ALT as the landing
    // altitude
    struct VehicleState {
        bool armed;
        uint64_t arm_time_us;           // time of the current arming, zero when disarmed
        bool likely_flying;
        FlightType flight_type;
        bool hover_return;              // a return from here would be flown in hover flight
        bool landing_descent;           // in the descent of a hover landing
        float landing_alt_m;            // height above home where a return's hover landing would start now, zero if unknown
        float landing_time_s;           // estimated duration of that hover landing, zero if unknown
        Location return_destination;    // where a return would land, e.g. home or a rally point
        float hover_return_climb_m;     // height a return from hover flight climbs before travelling, zero for none
        float hover_climb_speed_ms;     // climb rate of a return from hover flight
        float hover_return_speed_ms;    // ground speed of a return in hover flight
        float hover_approach_m;         // final distance of a fixed-wing return flown in hover, zero for none
        bool airspeed_control;          // fixed-wing throttle holds the cruise airspeed
        float cruise_airspeed_ms;       // airspeed of a fixed-wing return with airspeed control
        float throttle_pct;             // fixed-wing throttle
        float cruise_throttle_pct;      // fixed-wing cruise throttle
        float cruise_throttle_setting_pct; // fixed-wing cruise throttle before battery compensation
        float min_groundspeed_ms;       // fixed-wing minimum ground speed, zero for none
        float max_airspeed_ms;          // fixed-wing maximum airspeed, zero for none
    };

    bool enabled(void) const {
        return _enable != 0;
    }

    // call at 1Hz
    void update(const VehicleState &state);

private:
    static AP_ReturnEnergyMonitor *_singleton;

    enum class TravelModel : uint8_t {
        FIXED_WING = 1,
        HOVER = 2,
    };

    enum class Level : uint8_t {
        UNKNOWN = 0,
        SAFE = 1,
        NOTICE = 2,
        WARNING = 3,
        CRITICAL = 4,
    };

    // a return is flown as straight legs between these points, the
    // last of which is the landing point
    static constexpr uint8_t MAX_RETURN_PATH_POINTS = 2;

    AP_Int8 _enable;
    AP_Float _usable_wh;
    AP_Float _land_wh;
    AP_Float _safe_pct;
    AP_Int8 _batt_idx;

    bool message_due(bool force, float repeat_s);
    void reset_flight(void);
    bool get_consumed_wh(float &wh, uint8_t instance) const;
    float selected_usable_wh(void) const;
    float measured_landing_wh(const VehicleState &state) const;
    float selected_landing_wh(const VehicleState &state) const;
    bool estimate_automatic_usable_wh(float voltage_v, float &usable_wh) const;
    bool finish_automatic_usable_energy(void);
    void announce_automatic_usable_energy(void);
    void finish_takeoff_energy(const VehicleState &state);
    void update_takeoff_energy(const VehicleState &state);
    void update_takeoff_pause(bool climbing);
    void restart_takeoff_measurement(void);
    void update_landing_energy(const VehicleState &state);
    void report_flight_summary(const VehicleState &state);
    void update_energy_lost(bool armed);
    bool energy_lost(void) const;
    bool zero_volt_current(void) const;
    static float update_power_filter(bool valid, float filtered_w, float power_w, float dt_s);
    static float fixed_wing_cruise_setting(const VehicleState &state);
    bool fixed_wing_power_applies(const VehicleState &state) const;
    void learn_travel_power(const VehicleState &state, float dt_s);
    bool takeoff_message_delayed(void) const;
    bool selected_hover_power(float &hover_w);
    bool selected_travel_power(const VehicleState &state, float &travel_w, TravelModel &model);
    float fixed_wing_return_airspeed(const VehicleState &state) const;
    bool get_return_path(const VehicleState &state, Location *points, uint8_t &num_points) const;
    float estimate_hover_climb_wh(const VehicleState &state, float hover_w) const;
    const char *estimate_leg(const VehicleState &state, const Location &from, const Location &to,
                             float travel_w, TravelModel model,
                             float &groundspeed_ms, float &leg_wh) const;
    const char *estimate_return(const VehicleState &state, float travel_w, TravelModel model, float hover_w,
                                float &distance_m, float &groundspeed_ms, float &return_wh) const;
    static Level warning_level(float margin_pct, float warning_pct);
    void report_level(Level level, float remaining_wh, float required_wh);

    uint32_t _last_update_ms;
    uint32_t _last_message_ms;
    Level _last_level;
    bool _was_armed;
    uint64_t _arm_time_us;
    bool _was_enabled;
    int8_t _batt_idx_in_use;
    // per battery instance
    uint16_t _voltage_seen_mask;
    uint16_t _healthy_seen_mask;
    uint16_t _energy_lost_mask;
    uint16_t _zero_volt_current_mask;

    // travel power learning
    bool _fixed_wing_power_valid;
    float _fixed_wing_power_w;
    float _fixed_wing_learn_s;
    bool _fixed_wing_power_announced;
    bool _fixed_wing_airspeed_control;
    float _fixed_wing_airspeed_ms;
    float _fixed_wing_cruise_setting;
    uint32_t _no_cruise_power_ms;
    uint32_t _assisted_flight_ms;
    bool _hover_power_valid;
    float _hover_power_w;
    float _hover_learn_s;
    bool _hover_power_announced;

    // takeoff measurement and automatic usable energy
    bool _flight_start_valid;
    float _flight_start_consumed_wh;
    bool _takeoff_wh_valid;
    float _takeoff_wh;
    bool _automatic_usable_valid;
    float _automatic_usable_wh;
    float _takeoff_voltage_sum_v;
    uint32_t _takeoff_voltage_samples;
    bool _takeoff_hover_seen;
    bool _takeoff_measurement_open;
    bool _last_hover_consumed_valid;
    float _last_hover_consumed_wh;
    float _last_hover_alt_m;
    float _takeoff_wh_per_m;
    float _takeoff_alt_m;
    float _takeoff_power_w;
    uint32_t _takeoff_start_ms;
    uint32_t _last_hover_ms;
    uint32_t _takeoff_level_ms;
    uint32_t _takeoff_climb_ms;
    uint32_t _takeoff_pause_ms;
    uint32_t _takeoff_pause_last_ms;
    float _takeoff_pause_wh;
    float _takeoff_pause_last_wh;
    float _takeoff_pause_alt_m;
    float _takeoff_ignored_pause_wh;
    uint32_t _takeoff_ignored_pause_ms;
    bool _takeoff_below_alt_reported;
    bool _takeoff_voltage_open;
    bool _automatic_usable_announced;

    // flight statistics
    bool _flight_min_margin_valid;
    float _flight_min_margin_pct;
    bool _pre_descent_landing_valid;
    float _pre_descent_landing_wh;

    // landing measurement
    bool _fixed_wing_seen;
    bool _landing_valid;
    float _landing_start_wh;
    float _landing_end_wh;
};

namespace AP {
    AP_ReturnEnergyMonitor *return_energy_monitor();
};

#endif // AP_RETURN_ENERGY_MONITOR_ENABLED
