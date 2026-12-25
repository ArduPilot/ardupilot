#include "AP_ReturnEnergyMonitor.h"

#if AP_RETURN_ENERGY_MONITOR_ENABLED

#include <AP_AHRS/AP_AHRS.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

// configuration that is intentionally not exposed as parameters
static constexpr float MIN_TRAVEL_LEARN_S = 30.0;
static constexpr float WARNING_MARGIN_PCT = 30.0;
static constexpr float WARNING_REPEAT_S = 30.0;
static constexpr float CRITICAL_REPEAT_S = 15.0;
static constexpr float ERROR_REPEAT_S = 30.0;
static constexpr float AUTO_USABLE_CAPACITY_PCT = 75.0;
static constexpr float DEFAULT_LANDING_WH = 4.0;
static constexpr float MIN_TAKEOFF_ALT_M = 5.0;
static constexpr float TAKEOFF_LEVEL_CLIMB_MS = 0.3;
static constexpr float TAKEOFF_LEVEL_S = 5.0;
static constexpr float TAKEOFF_PAUSE_BAND_M = 0.25;
static constexpr float MIN_LOADED_PAUSE_ALT_M = 1.0;
static constexpr float TAKEOFF_MESSAGE_DELAY_S = 60.0;
static constexpr float CRUISE_POWER_MESSAGE_DELAY_S = 120.0;
// assisted flight that lasts longer than a transition gives no estimate
static constexpr float ASSISTED_FLIGHT_MESSAGE_DELAY_S = 60.0;
static constexpr float LEVEL_HYSTERESIS_PCT = 5.0;

static constexpr float MIN_GROUNDSPEED_MS = 1.0;
static constexpr float MIN_HOVER_LEARN_SPEED_MS = 1.0;
static constexpr float MAX_HOVER_LEARN_AIRSPEED_MS = 10.0;
static constexpr float CRUISE_LEARN_AIRSPEED_PCT = 10.0;
static constexpr float CRUISE_LEARN_THROTTLE_PCT = 20.0;
static constexpr float MIN_CRUISE_LEARN_THROTTLE_PCT = 50.0;
static constexpr float MAX_LEARN_CLIMB_MS = 1.5;
static constexpr float MAX_LEARN_SINK_MS = 0.5;
static constexpr float POWER_FILTER_TC_S = 30.0;
static constexpr float DESTINATION_RADIUS_M = 10.0;

AP_ReturnEnergyMonitor *AP_ReturnEnergyMonitor::_singleton;

const AP_Param::GroupInfo AP_ReturnEnergyMonitor::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Return energy monitor enable
    // @Description: Enables warnings when the estimated energy needed to return to home or a rally point and land approaches the energy left in the battery. Advisory only, it never changes mode. Only QuadPlanes are supported
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_ReturnEnergyMonitor, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: USE_WH
    // @DisplayName: Usable battery energy override
    // @Description: Usable pack energy from full. Zero estimates it from the REM_BAT_IDX battery monitor's capacity and its loaded voltage during takeoff. The estimate assumes the pack was fully charged when the autopilot started, so set this when flying on a partly used pack
    // @Range: 0 10000
    // @Units: Wh
    // @User: Advanced
    AP_GROUPINFO("USE_WH", 2, AP_ReturnEnergyMonitor, _usable_wh, 0),

    // @Param: LAND_WH
    // @DisplayName: Landing energy
    // @Description: Energy reserved for the landing. Zero estimates it from a hover takeoff: the takeoff energy scaled up by the ratio of the height the return's hover landing starts from to the takeoff altitude, or 4Wh without a hover takeoff. The estimate is at least the takeoff's average power or the learned hover power, whichever is larger, over the estimated landing time. A value above zero is used instead of the estimate, even if it is lower, and does not change with the landing height, Q_RTL_PAUSE_TIME or wind. Set it above the highest landing energy used that is reported on disarming, as a value too low delays the warnings. REM_SAFE_PCT is applied after selecting the landing energy
    // @Range: 0 1000
    // @Units: Wh
    // @User: Advanced
    AP_GROUPINFO("LAND_WH", 3, AP_ReturnEnergyMonitor, _land_wh, 0),

    // @Param: SAFE_PCT
    // @DisplayName: Required energy safety margin
    // @Description: Percentage added to the estimated return and landing energy
    // @Range: 0 100
    // @Units: %
    // @User: Advanced
    AP_GROUPINFO("SAFE_PCT", 4, AP_ReturnEnergyMonitor, _safe_pct, 25),

    // @Param: BAT_IDX
    // @DisplayName: Battery monitor index
    // @Description: Which battery monitor supplies the energy measurements. It must measure an electrical battery, as a fuel monitor does not report energy in Wh
    // @Values: 0:First battery, 1:Second battery
    // @Range: 0 15
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("BAT_IDX", 5, AP_ReturnEnergyMonitor, _batt_idx, 0),

    AP_GROUPEND
};

AP_ReturnEnergyMonitor::AP_ReturnEnergyMonitor()
{
    AP_Param::setup_object_defaults(this, var_info);
    if (_singleton != nullptr) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_HAL::panic("Too many return energy monitors");
#endif
        return;
    }
    _singleton = this;
}

// rate limit messages, returning true if one may be sent now
bool AP_ReturnEnergyMonitor::message_due(bool force, float repeat_s)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (force || now_ms - _last_message_ms >= uint32_t(repeat_s * 1000)) {
        _last_message_ms = now_ms;
        return true;
    }
    return false;
}

bool AP_ReturnEnergyMonitor::estimate_automatic_usable_wh(float voltage_v, float &usable_wh) const
{
    const int32_t capacity_mah = AP::battery().pack_capacity_mah(_batt_idx_in_use);
    if (capacity_mah <= 0 || !is_positive(voltage_v)) {
        return false;
    }
    usable_wh = capacity_mah * 0.001 * voltage_v * AUTO_USABLE_CAPACITY_PCT * 0.01;
    return true;
}

/*
  energy consumed from a battery.  A battery that does not know its
  energy, e.g. a DroneCAN battery with unknown capacities, may report
  it as NaN
 */
bool AP_ReturnEnergyMonitor::get_consumed_wh(float &wh, uint8_t instance) const
{
    return AP::battery().consumed_wh(wh, instance) && isfinite(wh);
}

float AP_ReturnEnergyMonitor::selected_usable_wh(void) const
{
    if (is_positive(_usable_wh)) {
        return _usable_wh;
    }
    return _automatic_usable_valid ? _automatic_usable_wh : 0.0;
}

/*
  the landing reserve.  A landing starting above the altitude the hover
  takeoff finished at needs more energy, so the takeoff energy is
  scaled up to it.  Never scale down, as much of the landing energy,
  such as positioning and the final descent, does not depend on
  altitude.  A descent is slower than a climb, so the reserve is at
  least the hover power, or the takeoff's average power if higher,
  over the vehicle's estimated landing time
 */
float AP_ReturnEnergyMonitor::measured_landing_wh(const VehicleState &state) const
{
    float landing_wh = DEFAULT_LANDING_WH;
    float landing_w = 0;
    if (_takeoff_wh_valid) {
        landing_wh = _takeoff_wh * MAX(1.0, state.landing_alt_m / _takeoff_alt_m);
        landing_w = _takeoff_power_w;
    }
    if (_hover_power_valid) {
        landing_w = MAX(landing_w, _hover_power_w);
    }
    return MAX(landing_wh, landing_w * state.landing_time_s / 3600.0);
}

/*
  REM_LAND_WH replaces the estimate, which is often well above what a
  landing uses, so the reserve can be tuned from the landing energy
  reported on disarming
 */
float AP_ReturnEnergyMonitor::selected_landing_wh(const VehicleState &state) const
{
    if (is_positive(_land_wh)) {
        return _land_wh;
    }
    return measured_landing_wh(state);
}

bool AP_ReturnEnergyMonitor::finish_automatic_usable_energy(void)
{
    if (!_takeoff_voltage_open || _takeoff_voltage_samples == 0) {
        return false;
    }
    _takeoff_voltage_open = false;
    const float average_voltage_v = _takeoff_voltage_sum_v / _takeoff_voltage_samples;
    _automatic_usable_valid = estimate_automatic_usable_wh(average_voltage_v, _automatic_usable_wh);
    return _automatic_usable_valid;
}

void AP_ReturnEnergyMonitor::announce_automatic_usable_energy(void)
{
    if (!_automatic_usable_valid || _automatic_usable_announced || is_positive(_usable_wh)) {
        return;
    }
    if (message_due(true, ERROR_REPEAT_S)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM %.1fWh usable calc'd", _automatic_usable_wh);
    }
    _automatic_usable_announced = true;
}

void AP_ReturnEnergyMonitor::reset_flight(void)
{
    _last_level = Level::UNKNOWN;
    _fixed_wing_power_valid = false;
    _fixed_wing_learn_s = 0;
    _fixed_wing_power_announced = false;
    _no_cruise_power_ms = 0;
    _assisted_flight_ms = 0;
    _hover_power_valid = false;
    _hover_learn_s = 0;
    _hover_power_announced = false;
    _flight_start_valid = false;
    _takeoff_wh_valid = false;
    _automatic_usable_valid = false;
    _takeoff_voltage_sum_v = 0;
    _takeoff_voltage_samples = 0;
    _takeoff_hover_seen = false;
    _takeoff_measurement_open = true;
    _last_hover_consumed_valid = false;
    _takeoff_level_ms = 0;
    _takeoff_pause_ms = 0;
    _takeoff_ignored_pause_wh = 0;
    _takeoff_ignored_pause_ms = 0;
    _takeoff_below_alt_reported = false;
    _takeoff_voltage_open = true;
    _automatic_usable_announced = false;
    _flight_min_margin_valid = false;
    _pre_descent_landing_valid = false;
    _fixed_wing_seen = false;
    _landing_valid = false;
}

void AP_ReturnEnergyMonitor::finish_takeoff_energy(const VehicleState &state)
{
    if (!_takeoff_measurement_open) {
        return;
    }
    _takeoff_measurement_open = false;
    finish_automatic_usable_energy();
    if (_last_hover_alt_m < MIN_TAKEOFF_ALT_M) {
        // too little of a climb to represent a landing
        if (message_due(true, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM land: takeoff below %.0fm, not learned", MIN_TAKEOFF_ALT_M);
        }
        announce_automatic_usable_energy();
        return;
    }
    const float takeoff_wh = _last_hover_consumed_wh - _flight_start_consumed_wh - _takeoff_ignored_pause_wh;
    const uint32_t takeoff_ms = _last_hover_ms - _takeoff_start_ms;
    const float takeoff_s = (takeoff_ms - MIN(_takeoff_ignored_pause_ms, takeoff_ms)) * 0.001;
    if (!is_positive(takeoff_wh) || takeoff_s < 1) {
        // a coarse or reset energy counter must not remove the reserve
        if (message_due(true, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM land: no takeoff energy, not learned");
        }
        announce_automatic_usable_energy();
        return;
    }
    _takeoff_wh = takeoff_wh;
    _takeoff_wh_valid = true;
    _takeoff_alt_m = _last_hover_alt_m;
    // energy since arming over time since lifting off, so the average
    // power is not diluted by time on the ground
    _takeoff_power_w = takeoff_wh * 3600.0 / takeoff_s;
    _takeoff_wh_per_m = takeoff_wh / _last_hover_alt_m;
    if (message_due(true, ERROR_REPEAT_S)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM learned: land %.1fWh, %.0fm to %.0fm",
                      measured_landing_wh(state), _takeoff_alt_m, state.landing_alt_m);
    }
    announce_automatic_usable_energy();
}

/*
  measure the hover portion of a takeoff, up to the first horizontal
  movement in hover flight or holding a height above
  MIN_TAKEOFF_ALT_M, or the start of the transition to fixed-wing
  flight, for use as the landing reserve.  The loaded
  voltage during takeoff sets the automatic usable energy
 */
void AP_ReturnEnergyMonitor::update_takeoff_energy(const VehicleState &state)
{
    if (!_flight_start_valid) {
        return;
    }
    if (!_takeoff_measurement_open && !_takeoff_voltage_open) {
        return;
    }

    const bool hover = state.flight_type == FlightType::HOVER;
    AP_BattMonitor &battery = AP::battery();

    if (_takeoff_voltage_open) {
        const float voltage = battery.voltage(_batt_idx_in_use);
        float pos_d_m;
        AP::ahrs().get_relative_position_D_home(pos_d_m);
        // motors spooled on the ground are not loaded
        const bool on_ground = hover && -pos_d_m < MIN_LOADED_PAUSE_ALT_M &&
            AP::ahrs().groundspeed_vector().length() < MIN_HOVER_LEARN_SPEED_MS;
        if (is_positive(voltage) && !on_ground) {
            _takeoff_voltage_sum_v += voltage;
            _takeoff_voltage_samples++;
        }
    }

    if (!hover && !_takeoff_hover_seen) {
        // a fixed-wing takeoff is never eligible for landing energy
        // learning later in the flight, including after a hover
        _takeoff_measurement_open = false;
        if (state.flight_type != FlightType::TRANSITION && finish_automatic_usable_energy()) {
            announce_automatic_usable_energy();
        }
        return;
    }

    if (hover) {
        // a missing reading is lost energy, see update_energy_lost()
        float consumed_wh;
        if (!get_consumed_wh(consumed_wh, _batt_idx_in_use)) {
            return;
        }
        const uint32_t now_ms = AP_HAL::millis();
        if (!_takeoff_hover_seen) {
            _takeoff_start_ms = now_ms;
            _takeoff_climb_ms = now_ms;
            if (_takeoff_measurement_open && message_due(true, ERROR_REPEAT_S)) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM takeoff learning started");
            }
        }
        _takeoff_hover_seen = true;
        _last_hover_consumed_wh = consumed_wh;
        _last_hover_consumed_valid = true;
        _last_hover_ms = now_ms;
        float pos_d_m;
        AP::ahrs().get_relative_position_D_home(pos_d_m);
        _last_hover_alt_m = -pos_d_m;
        Vector3f velocity;
        const bool velocity_valid = AP::ahrs().get_velocity_NED(velocity);
        // without a velocity a pause is still ended by its height
        const bool climbing = velocity_valid && fabsf(velocity.z) > TAKEOFF_LEVEL_CLIMB_MS;
        update_takeoff_pause(climbing);
        if (!velocity_valid) {
            return;
        }
        if (climbing) {
            _takeoff_climb_ms = now_ms;
        }
        if (climbing || _last_hover_alt_m < MIN_TAKEOFF_ALT_M) {
            _takeoff_level_ms = 0;
        } else if (_takeoff_level_ms == 0) {
            _takeoff_level_ms = now_ms;
        }
        const bool holding_height = _takeoff_level_ms != 0 && now_ms - _takeoff_level_ms >= TAKEOFF_LEVEL_S * 1000;
        const bool horizontal_movement = fabsf(velocity.z) <= MAX_LEARN_CLIMB_MS &&
            velocity.xy().length() >= MIN_HOVER_LEARN_SPEED_MS;
        // off the ground, so the motors are carrying the vehicle
        const bool low_pause = _takeoff_pause_ms != 0 &&
            _takeoff_pause_alt_m >= MIN_LOADED_PAUSE_ALT_M &&
            _takeoff_pause_last_ms - _takeoff_pause_ms >= TAKEOFF_LEVEL_S * 1000;
        if ((holding_height || horizontal_movement) && _last_hover_alt_m >= MIN_TAKEOFF_ALT_M) {
            // the climb has finished.  Later hover flight, such as
            // flying away in a hover only flight, is not part of the
            // takeoff
            if (_takeoff_measurement_open && _last_hover_consumed_valid) {
                finish_takeoff_energy(state);
            } else if (finish_automatic_usable_energy()) {
                announce_automatic_usable_energy();
            }
        } else if (low_pause || horizontal_movement) {
            // the voltage is already loaded in a low hover, and a hover
            // flight may never climb above MIN_TAKEOFF_ALT_M
            if (finish_automatic_usable_energy()) {
                announce_automatic_usable_energy();
            }
            if (_takeoff_measurement_open && !_takeoff_below_alt_reported) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM takeoff learning waiting for %.0fm", MIN_TAKEOFF_ALT_M);
                _takeoff_below_alt_reported = true;
            }
        }
        return;
    }

    // freeze at the last hover sample so transition energy is not
    // included in the landing reserve
    if (_takeoff_measurement_open && _last_hover_consumed_valid) {
        finish_takeoff_energy(state);
    } else if (state.flight_type != FlightType::TRANSITION && finish_automatic_usable_energy()) {
        announce_automatic_usable_energy();
    }
}

/*
  leave a hover at a steady height below MIN_TAKEOFF_ALT_M that lasts
  TAKEOFF_LEVEL_S or more, e.g. checking the vehicle before climbing
  away, out of the takeoff measurement, so it does not dilute the
  climb's average power.  The pause ends at the first sample more than
  TAKEOFF_PAUSE_BAND_M from the height it started at, so a slow climb
  or a gentle climb away from the pause stays in the measurement, and
  a hold at a new height starts a new pause
 */
void AP_ReturnEnergyMonitor::update_takeoff_pause(bool climbing)
{
    const bool low_and_level = !climbing && _last_hover_alt_m < MIN_TAKEOFF_ALT_M;
    if (_takeoff_pause_ms != 0) {
        if (low_and_level && fabsf(_last_hover_alt_m - _takeoff_pause_alt_m) <= TAKEOFF_PAUSE_BAND_M) {
            _takeoff_pause_last_ms = _last_hover_ms;
            _takeoff_pause_last_wh = _last_hover_consumed_wh;
            return;
        }
        const uint32_t pause_ms = _takeoff_pause_last_ms - _takeoff_pause_ms;
        if (pause_ms >= TAKEOFF_LEVEL_S * 1000) {
            _takeoff_ignored_pause_ms += pause_ms;
            _takeoff_ignored_pause_wh += MAX(_takeoff_pause_last_wh - _takeoff_pause_wh, 0.0);
        }
        _takeoff_pause_ms = 0;
    }
    // a low pause also ends the voltage window, which stays open when the
    // takeoff cannot be measured
    if (low_and_level && (_takeoff_measurement_open || _takeoff_voltage_open)) {
        _takeoff_pause_ms = _last_hover_ms;
        _takeoff_pause_last_ms = _last_hover_ms;
        _takeoff_pause_wh = _last_hover_consumed_wh;
        _takeoff_pause_last_wh = _last_hover_consumed_wh;
        _takeoff_pause_alt_m = _last_hover_alt_m;
    }
}

/*
  start the takeoff measurement again after the vehicle settled back
  on the ground before the takeoff ended.  No samples are taken on the
  ground, so the wait would otherwise stay in the takeoff time
 */
void AP_ReturnEnergyMonitor::restart_takeoff_measurement(void)
{
    if (!_takeoff_measurement_open || !_takeoff_hover_seen) {
        return;
    }
    float consumed_wh;
    if (!get_consumed_wh(consumed_wh, _batt_idx_in_use)) {
        return;
    }
    _flight_start_consumed_wh = consumed_wh;
    _takeoff_hover_seen = false;
    _last_hover_consumed_valid = false;
    _takeoff_level_ms = 0;
    _takeoff_pause_ms = 0;
    _takeoff_ignored_pause_wh = 0;
    _takeoff_ignored_pause_ms = 0;
}

/*
  measure the energy of the final hover portion of a flight: from the
  last entry into hover flight after fixed-wing flight until disarm.
  A flight without fixed-wing flight is measured from the start of the
  landing descent
 */
void AP_ReturnEnergyMonitor::update_landing_energy(const VehicleState &state)
{
    float consumed_wh;
    if (!get_consumed_wh(consumed_wh, _batt_idx_in_use)) {
        return;
    }
    if (state.flight_type == FlightType::HOVER) {
        if (!_landing_valid && (_fixed_wing_seen || state.landing_descent)) {
            _landing_start_wh = consumed_wh;
            _landing_valid = true;
        }
        if (_landing_valid) {
            _landing_end_wh = consumed_wh;
        }
        return;
    }
    // leaving hover flight restarts the measurement at the next hover
    _landing_valid = false;
    if (state.flight_type == FlightType::FIXED_WING && state.likely_flying) {
        _fixed_wing_seen = true;
    }
}

void AP_ReturnEnergyMonitor::report_flight_summary(const VehicleState &state)
{
    if (!_flight_start_valid) {
        return;
    }
    if (energy_lost() || zero_volt_current()) {
        // the energy left and the landing measurement miss the Wh not
        // counted
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM stats: consumed energy unavailable");
        _last_message_ms = AP_HAL::millis();
        return;
    }
    float consumed_wh;
    if (!get_consumed_wh(consumed_wh, _batt_idx_in_use)) {
        return;
    }
    const float usable_wh = selected_usable_wh();
    const float remaining_wh = usable_wh - consumed_wh;
    // the reserve held before the landing descent, as during the
    // descent QRTL lowers its destination to home's altitude
    const float landing_wh = _pre_descent_landing_valid ? _pre_descent_landing_wh : selected_landing_wh(state);
    if (!is_positive(usable_wh)) {
        // the energy left is unknown
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM stats: land %.1fWh", landing_wh);
    } else if (_flight_min_margin_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM stats: land %.1fWh, left %.1fWh, margin %.0f%%",
                      landing_wh, remaining_wh, _flight_min_margin_pct);
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM stats: land %.1fWh, left %.1fWh, margin --",
                      landing_wh, remaining_wh);
    }
    if (_landing_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM stats: landing used %.1fWh",
                      MAX(_landing_end_wh - _landing_start_wh, 0.0));
    }
    _last_message_ms = AP_HAL::millis();
}

float AP_ReturnEnergyMonitor::update_power_filter(bool valid, float filtered_w, float power_w, float dt_s)
{
    if (!valid) {
        return power_w;
    }
    const float alpha = dt_s / (POWER_FILTER_TC_S + dt_s);
    // a low power descent must not make the learned reserve optimistic
    return MAX(filtered_w, filtered_w + alpha * (power_w - filtered_w));
}

/*
  the cruise setting fixed-wing power is learned at: the cruise
  airspeed with airspeed control, otherwise the cruise throttle
 */
float AP_ReturnEnergyMonitor::fixed_wing_cruise_setting(const VehicleState &state)
{
    return state.airspeed_control ? state.cruise_airspeed_ms : state.cruise_throttle_setting_pct;
}

/*
  power learned at one cruise speed does not hold for a return flown
  at another, e.g. after an airspeed sensor failure or a change of
  AIRSPEED_CRUISE or TRIM_THROTTLE
 */
bool AP_ReturnEnergyMonitor::fixed_wing_power_applies(const VehicleState &state) const
{
    return state.airspeed_control == _fixed_wing_airspeed_control &&
        is_equal(fixed_wing_cruise_setting(state), _fixed_wing_cruise_setting);
}

void AP_ReturnEnergyMonitor::learn_travel_power(const VehicleState &state, float dt_s)
{
    if (state.flight_type == FlightType::TRANSITION || state.landing_descent) {
        return;
    }

    const AP_AHRS &ahrs = AP::ahrs();
    Vector3f velocity;
    // a descent needs less power than level flight, and the filter
    // only rises after its first sample, so a climb is safer to learn
    if (!ahrs.get_velocity_NED(velocity) ||
        velocity.z < -MAX_LEARN_CLIMB_MS || velocity.z > MAX_LEARN_SINK_MS) {
        return;
    }

    AP_BattMonitor &battery = AP::battery();
    const float voltage = battery.voltage(_batt_idx_in_use);
    float current;
    if (!battery.current_amps(current, _batt_idx_in_use) || !is_positive(voltage) || !is_positive(current)) {
        return;
    }
    const float power_w = voltage * current;

    if (state.flight_type == FlightType::HOVER) {
        // exclude wing-borne hover positioning after a transition
        float airspeed;
        if (!ahrs.airspeed_EAS(airspeed) || airspeed > MAX_HOVER_LEARN_AIRSPEED_MS) {
            return;
        }
        if (velocity.xy().length() < MIN_HOVER_LEARN_SPEED_MS) {
            return;
        }
        _hover_power_w = update_power_filter(_hover_power_valid, _hover_power_w, power_w, dt_s);
        _hover_power_valid = true;
        _hover_learn_s += dt_s;
    } else {
        float airspeed;
        if (!ahrs.airspeed_EAS(airspeed)) {
            return;
        }
        if (_fixed_wing_power_valid && !fixed_wing_power_applies(state)) {
            _fixed_wing_power_valid = false;
            _fixed_wing_learn_s = 0;
            _fixed_wing_power_announced = false;
        }
        if (state.airspeed_control) {
            // the return is flown at cruise airspeed, so only learn there
            if (fabsf(airspeed - state.cruise_airspeed_ms) > state.cruise_airspeed_ms * CRUISE_LEARN_AIRSPEED_PCT * 0.01) {
                return;
            }
            // rising air holds cruise airspeed on little throttle
            if (!is_positive(state.throttle_pct) ||
                state.throttle_pct < state.cruise_throttle_pct * MIN_CRUISE_LEARN_THROTTLE_PCT * 0.01) {
                return;
            }
        } else {
            // without airspeed control the return is flown at about
            // cruise throttle, so learn there along with its airspeed
            if (!is_positive(state.cruise_throttle_pct) ||
                fabsf(state.throttle_pct - state.cruise_throttle_pct) > state.cruise_throttle_pct * CRUISE_LEARN_THROTTLE_PCT * 0.01) {
                return;
            }
            // the airspeed estimate is wrong until the wind estimate
            // settles, so follow recent samples rather than averaging
            if (!_fixed_wing_power_valid) {
                _fixed_wing_airspeed_ms = airspeed;
            } else {
                _fixed_wing_airspeed_ms += (airspeed - _fixed_wing_airspeed_ms) * dt_s / (POWER_FILTER_TC_S + dt_s);
            }
        }
        _fixed_wing_power_w = update_power_filter(_fixed_wing_power_valid, _fixed_wing_power_w, power_w, dt_s);
        _fixed_wing_power_valid = true;
        _fixed_wing_airspeed_control = state.airspeed_control;
        _fixed_wing_cruise_setting = fixed_wing_cruise_setting(state);
        _fixed_wing_learn_s += dt_s;
    }
}

/*
  quiet during a normal takeoff, but a low hover that never finishes
  the takeoff measurement must not stay silent.  The delay restarts
  while climbing, so a long climb is still a normal takeoff
 */
bool AP_ReturnEnergyMonitor::takeoff_message_delayed(void) const
{
    return _takeoff_measurement_open &&
        (!_takeoff_hover_seen || AP_HAL::millis() - _takeoff_climb_ms < TAKEOFF_MESSAGE_DELAY_S * 1000);
}

bool AP_ReturnEnergyMonitor::selected_hover_power(float &hover_w)
{
    if (!_hover_power_valid || _hover_learn_s < MIN_TRAVEL_LEARN_S) {
        // before hover power is learned, use the hover takeoff's
        // average power, which includes the extra power of climbing
        if (_takeoff_wh_valid && is_positive(_takeoff_power_w)) {
            hover_w = _takeoff_power_w;
            return true;
        }
        if (!takeoff_message_delayed() && message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM hover power unknown");
        }
        return false;
    }
    if (!_hover_power_announced) {
        if (message_due(true, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM learned: hover %.0fW", _hover_power_w);
        }
        _hover_power_announced = true;
    }
    hover_w = _hover_power_w;
    return true;
}

bool AP_ReturnEnergyMonitor::selected_travel_power(const VehicleState &state, float &travel_w, TravelModel &model)
{
    if (state.hover_return) {
        model = TravelModel::HOVER;
        _no_cruise_power_ms = 0;
        return selected_hover_power(travel_w);
    }

    model = TravelModel::FIXED_WING;
    if (!_fixed_wing_power_valid || _fixed_wing_learn_s < MIN_TRAVEL_LEARN_S ||
        !fixed_wing_power_applies(state)) {
        // cruise power may never be learned, e.g. if the vehicle
        // never flies near its cruise airspeed or the battery does
        // not report power, so the pilot must know there is no estimate
        const uint32_t now_ms = AP_HAL::millis();
        if (_no_cruise_power_ms == 0) {
            _no_cruise_power_ms = now_ms;
        }
        if (now_ms - _no_cruise_power_ms > CRUISE_POWER_MESSAGE_DELAY_S * 1000 &&
            message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM cruise power not learned");
        }
        return false;
    }
    _no_cruise_power_ms = 0;
    if (!_fixed_wing_power_announced) {
        if (message_due(true, ERROR_REPEAT_S)) {
            if (_fixed_wing_airspeed_control) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM learned: cruise %.0fW", _fixed_wing_power_w);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM learned: cruise %.0fW %.1fm/s", _fixed_wing_power_w, _fixed_wing_airspeed_ms);
            }
        }
        _fixed_wing_power_announced = true;
    }
    travel_w = _fixed_wing_power_w;
    return true;
}

/*
  equivalent airspeed of a fixed-wing return: the cruise airspeed with
  airspeed control, otherwise the airspeed learned at cruise throttle
 */
float AP_ReturnEnergyMonitor::fixed_wing_return_airspeed(const VehicleState &state) const
{
    if (state.airspeed_control) {
        return state.cruise_airspeed_ms;
    }
    return _fixed_wing_power_valid ? _fixed_wing_airspeed_ms : 0;
}

/*
  fill points with the return path, starting at the current position
  and ending at the vehicle's return destination.  This is a straight
  line; path planning, e.g. around fences, would add points between
  the two
 */
bool AP_ReturnEnergyMonitor::get_return_path(const VehicleState &state, Location *points, uint8_t &num_points) const
{
    const AP_AHRS &ahrs = AP::ahrs();
    if (!ahrs.home_is_set() || !ahrs.get_location(points[0])) {
        return false;
    }
    points[1] = state.return_destination;
    num_points = 2;
    return true;
}

/*
  estimate the energy of the climb a return from hover flight makes
  before travelling.  The hover takeoff's energy per metre includes
  the extra power of climbing, so use it when it is larger than hover
  power over the climb time
 */
float AP_ReturnEnergyMonitor::estimate_hover_climb_wh(const VehicleState &state, float hover_w) const
{
    if (!is_positive(state.hover_return_climb_m)) {
        return 0;
    }
    float climb_wh = 0;
    if (is_positive(state.hover_climb_speed_ms)) {
        climb_wh = hover_w * (state.hover_return_climb_m / state.hover_climb_speed_ms) / 3600.0;
    }
    if (_takeoff_wh_valid) {
        climb_wh = MAX(climb_wh, _takeoff_wh_per_m * state.hover_return_climb_m);
    }
    return climb_wh;
}

/*
  estimate the ground speed and energy to fly one straight leg.
  Returns nullptr on success, or the reason no estimate could be made
 */
const char *AP_ReturnEnergyMonitor::estimate_leg(const VehicleState &state, const Location &from, const Location &to,
                                                 float travel_w, TravelModel model,
                                                 float &groundspeed_ms, float &leg_wh) const
{
    const float distance_m = from.get_distance(to);

    if (model == TravelModel::HOVER) {
        groundspeed_ms = state.hover_return_speed_ms;
        if (groundspeed_ms < MIN_GROUNDSPEED_MS) {
            return "hover return speed invalid";
        }
        leg_wh = travel_w * (distance_m / groundspeed_ms) / 3600.0;
        return nullptr;
    }

    Vector3f wind;
    if (!AP::ahrs().get_wind(wind)) {
        return "wind unavailable";
    }

    // airspeeds are equivalent airspeeds, the wind is a true airspeed
    const float eas2tas = AP::ahrs().get_EAS2TAS();
    const float cruise_airspeed = fixed_wing_return_airspeed(state) * eas2tas;
    if (!is_positive(cruise_airspeed)) {
        return "cruise airspeed invalid";
    }

    const float bearing = from.get_bearing(to);
    const float bearing_sin = sinf(bearing);
    const float bearing_cos = cosf(bearing);
    const float tailwind = wind.x * bearing_cos + wind.y * bearing_sin;
    const float crosswind = -wind.x * bearing_sin + wind.y * bearing_cos;

    // the vehicle raises its airspeed, up to its maximum, to hold its
    // minimum ground speed.  Without airspeed control it cannot
    float airspeed = cruise_airspeed;
    if (state.airspeed_control && is_positive(state.min_groundspeed_ms)) {
        const float required_airspeed = norm(MAX(state.min_groundspeed_ms - tailwind, 0.0), crosswind);
        if (required_airspeed > airspeed) {
            airspeed = required_airspeed;
            if (is_positive(state.max_airspeed_ms)) {
                airspeed = MIN(airspeed, MAX(state.max_airspeed_ms * eas2tas, cruise_airspeed));
            }
        }
    }

    if (fabsf(crosswind) >= airspeed) {
        return "crosswind exceeds airspeed";
    }

    groundspeed_ms = safe_sqrt(sq(airspeed) - sq(crosswind)) + tailwind;
    if (groundspeed_ms < MIN_GROUNDSPEED_MS) {
        return "headwind prevents return";
    }

    // fixed-wing power commonly rises approximately with airspeed
    // cubed.  This deliberately conservative approximation covers the
    // vehicle raising airspeed to hold its minimum ground speed in a
    // headwind
    const float airspeed_ratio = airspeed / cruise_airspeed;
    const float leg_power_w = travel_w * MAX(1.0, airspeed_ratio * airspeed_ratio * airspeed_ratio);

    leg_wh = leg_power_w * (distance_m / groundspeed_ms) / 3600.0;
    return nullptr;
}

/*
  estimate the distance, ground speed on the first leg and energy to
  return.  Returns nullptr on success, or the reason no estimate could
  be made
 */
const char *AP_ReturnEnergyMonitor::estimate_return(const VehicleState &state, float travel_w, TravelModel model, float hover_w,
                                                    float &distance_m, float &groundspeed_ms, float &return_wh) const
{
    Location points[MAX_RETURN_PATH_POINTS];
    uint8_t num_points = 0;
    if (!get_return_path(state, points, num_points)) {
        return "position unavailable";
    }

    distance_m = 0;
    groundspeed_ms = 0;
    return_wh = model == TravelModel::HOVER ? estimate_hover_climb_wh(state, travel_w) : 0;
    if (points[0].get_distance(points[num_points-1]) <= DESTINATION_RADIUS_M) {
        distance_m = points[0].get_distance(points[num_points-1]);
        return nullptr;
    }

    for (uint8_t i = 1; i < num_points; i++) {
        const float leg_m = points[i-1].get_distance(points[i]);
        Location travel_end = points[i];
        float hover_m = 0;
        if (model == TravelModel::FIXED_WING && i == num_points-1 && is_positive(state.hover_approach_m)) {
            // the end of a fixed-wing return is flown in hover
            hover_m = MIN(state.hover_approach_m, leg_m);
            travel_end = points[i-1];
            travel_end.offset_bearing(points[i-1].get_bearing_to(points[i]) * 0.01, leg_m - hover_m);
        }
        float leg_groundspeed_ms;
        float leg_wh = 0;
        if (leg_m > hover_m) {
            const char *reason = estimate_leg(state, points[i-1], travel_end, travel_w, model, leg_groundspeed_ms, leg_wh);
            if (reason != nullptr) {
                return reason;
            }
            if (i == 1) {
                groundspeed_ms = leg_groundspeed_ms;
            }
        }
        if (is_positive(hover_m)) {
            float hover_wh;
            const char *reason = estimate_leg(state, travel_end, points[i], hover_w, TravelModel::HOVER, leg_groundspeed_ms, hover_wh);
            if (reason != nullptr) {
                return reason;
            }
            if (i == 1 && leg_m <= hover_m) {
                groundspeed_ms = leg_groundspeed_ms;
            }
            leg_wh += hover_wh;
        }
        distance_m += leg_m;
        return_wh += leg_wh;
    }
    return nullptr;
}

AP_ReturnEnergyMonitor::Level AP_ReturnEnergyMonitor::warning_level(float margin_pct, float warning_pct)
{
    if (margin_pct <= 0) {
        return Level::CRITICAL;
    }
    if (margin_pct <= warning_pct) {
        return Level::WARNING;
    }
    if (margin_pct <= warning_pct * 2) {
        return Level::NOTICE;
    }
    return Level::SAFE;
}

void AP_ReturnEnergyMonitor::report_level(Level level, float remaining_wh, float required_wh)
{
    const bool changed = level != _last_level;
    switch (level) {
    case Level::CRITICAL:
        if (message_due(changed, CRITICAL_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "REM CRIT: %.0fWh left, %.0fWh needed", remaining_wh, required_wh);
        }
        break;
    case Level::WARNING:
        if (message_due(changed, WARNING_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "REM WARN: %.0fWh left, %.0fWh needed", remaining_wh, required_wh);
        }
        break;
    case Level::NOTICE:
        if (changed && message_due(true, WARNING_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "REM low: %.0fWh margin", remaining_wh - required_wh);
        }
        break;
    case Level::SAFE:
    case Level::UNKNOWN:
        break;
    }
    _last_level = level;
}

// @LoggerMessage: REM
// @Description: Return energy monitor
// @Field: TimeUS: Time since system startup
// @Field: Dist: distance along the return path
// @Field: GS: ground speed on the first leg of the return
// @Field: RemWh: usable energy remaining
// @Field: ReqWh: required energy, including REM_SAFE_PCT
// @Field: RetWh: return energy
// @Field: LandWh: landing energy
// @Field: PwrW: present battery power
// @Field: TrvW: learned travel power in use
// @Field: Model: travel power model
// @FieldValueEnum: Model: AP_ReturnEnergyMonitor::TravelModel
// @Field: Mrgn: reserve margin
// @Field: AS: equivalent airspeed of a fixed-wing return

/*
  Wh are not counted while a monitor that has reported voltage reads
  0V, e.g. a failed analog voltage pin, while a monitor that integrates
  its own current is unhealthy, while a healthy monitor has no energy
  reading, e.g. a scripted battery without a current, or while current
  is counted in flight before the voltage of a monitor first appears.
  The consumed energy counter runs from boot, so the Wh missed stay
  missing until reboot.  Each battery is checked, so going back to one
  after a REM_BAT_IDX change keeps its loss.  Only armed flight is
  checked: a disarmed gap, such as a pack unplugged on the bench, draws
  little or no energy.  A current-only monitor reports 0V throughout
 */
void AP_ReturnEnergyMonitor::update_energy_lost(bool armed)
{
    AP_BattMonitor &battery = AP::battery();
    for (uint8_t i = 0; i < MIN(battery.num_instances(), 16); i++) {
        const uint16_t mask = 1U << i;
        if (!battery.healthy(i)) {
            if (armed && (_healthy_seen_mask & mask)) {
                _energy_lost_mask |= mask;
            }
            continue;
        }
        _healthy_seen_mask |= mask;
        float consumed_wh;
        if (armed && !get_consumed_wh(consumed_wh, i)) {
            _energy_lost_mask |= mask;
        }
        if (is_positive(battery.voltage(i))) {
            if (_zero_volt_current_mask & mask) {
                // current was counted in flight while the voltage was not
                _energy_lost_mask |= mask;
            }
            _voltage_seen_mask |= mask;
        } else if (armed) {
            float consumed_mah;
            if (_voltage_seen_mask & mask) {
                _energy_lost_mask |= mask;
            } else if (battery.consumed_mah(consumed_mah, i) && is_positive(consumed_mah)) {
                _zero_volt_current_mask |= mask;
            }
        }
    }
}

bool AP_ReturnEnergyMonitor::energy_lost(void) const
{
    return _batt_idx_in_use >= 0 && _batt_idx_in_use < 16 && (_energy_lost_mask & (1U << _batt_idx_in_use));
}

/*
  current has been counted in flight with no voltage seen yet, so no Wh
  were counted.  It becomes a loss if the voltage appears
 */
bool AP_ReturnEnergyMonitor::zero_volt_current(void) const
{
    if (_batt_idx_in_use < 0 || _batt_idx_in_use >= 16) {
        return false;
    }
    const uint16_t mask = 1U << _batt_idx_in_use;
    return (_zero_volt_current_mask & mask) && !(_voltage_seen_mask & mask);
}

void AP_ReturnEnergyMonitor::update(const VehicleState &state)
{
    // also kept while disabled, so that time is not counted as learning
    const uint32_t now_ms = AP_HAL::millis();
    const float dt_s = MIN((now_ms - _last_update_ms) * 0.001, 5.0);
    _last_update_ms = now_ms;

    if (!enabled()) {
        // treat enabling while armed as a new flight
        _was_armed = false;
        _was_enabled = false;
        // keep checking, so a loss while disabled is still caught
        update_energy_lost(state.armed);
        return;
    }
    const bool enabled_while_armed = !_was_enabled && state.armed;
    _was_enabled = true;
    // the arming time catches a disarm and rearm between two updates
    const bool new_arming = state.armed && (!_was_armed || state.arm_time_us != _arm_time_us);
    _arm_time_us = state.arm_time_us;

    if (state.flight_type != FlightType::TRANSITION) {
        _assisted_flight_ms = 0;
    }

    AP_BattMonitor &battery = AP::battery();
    // REM_BAT_IDX is read once, as a script may change it during the update
    const int8_t batt_idx = _batt_idx;
    // a different battery in flight has its own energy counters and
    // capacity, so start again as if enabled in flight
    const bool battery_changed = state.armed && _was_armed && batt_idx != _batt_idx_in_use;
    _batt_idx_in_use = batt_idx;
    const bool battery_instance_valid = batt_idx >= 0 && batt_idx < battery.num_instances();

    update_energy_lost(state.armed || _was_armed);

    if (_was_armed && (!state.armed || new_arming)) {
        report_flight_summary(state);
    }
    if (new_arming || battery_changed) {
        reset_flight();
        if ((enabled_while_armed || battery_changed) && state.likely_flying) {
            // enabled in flight, so the takeoff cannot be measured
            _takeoff_measurement_open = false;
        }
        if (battery_instance_valid) {
            _flight_start_valid = get_consumed_wh(_flight_start_consumed_wh, _batt_idx_in_use);
            _automatic_usable_valid = estimate_automatic_usable_wh(battery.voltage(_batt_idx_in_use), _automatic_usable_wh);
        }
        if (message_due(true, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "REM return energy monitoring active");
        }
    }
    _was_armed = state.armed;

    if (state.armed && battery_instance_valid && !energy_lost()) {
        update_landing_energy(state);
    }
    if (state.armed && !state.likely_flying && _flight_start_valid &&
        battery_instance_valid && !energy_lost()) {
        restart_takeoff_measurement();
    }
    if (!state.armed || !state.likely_flying) {
        return;
    }

    if (!battery_instance_valid) {
        if (message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM battery instance invalid");
        }
        return;
    }
    if (!battery.healthy(_batt_idx_in_use)) {
        if (message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM battery monitor unhealthy");
        }
        return;
    }

    if (energy_lost()) {
        if (message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM consumed energy unavailable");
        }
        return;
    }

    if (!_flight_start_valid) {
        // the battery was not usable at arming, e.g. REM_BAT_IDX was
        // corrected in flight.  The takeoff was not measured
        _takeoff_measurement_open = false;
        _flight_start_valid = get_consumed_wh(_flight_start_consumed_wh, _batt_idx_in_use);
    }
    update_takeoff_energy(state);
    const float usable_wh = selected_usable_wh();
    if (!is_positive(usable_wh)) {
        if (!takeoff_message_delayed() && message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM set USE_WH or battery capacity");
        }
        return;
    }
    float consumed_wh;
    if (!get_consumed_wh(consumed_wh, _batt_idx_in_use)) {
        if (message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM consumed energy unavailable");
        }
        return;
    }

    const float landing_wh = selected_landing_wh(state);
    if (!state.landing_descent) {
        _pre_descent_landing_wh = landing_wh;
        _pre_descent_landing_valid = true;
    }
    learn_travel_power(state, dt_s);
    if (state.flight_type == FlightType::TRANSITION) {
        // no estimate is made in assisted flight, as the wind may not be
        // estimated.  Sustained assisted flight, e.g. with VTOL assist
        // forced on, gives no estimate at all, so the pilot must know
        if (_assisted_flight_ms == 0) {
            _assisted_flight_ms = now_ms;
        }
        if (now_ms - _assisted_flight_ms > ASSISTED_FLIGHT_MESSAGE_DELAY_S * 1000 &&
            message_due(false, ERROR_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "REM no estimate in assisted flight");
        }
        return;
    }

    float travel_w;
    TravelModel model;
    if (!selected_travel_power(state, travel_w, model)) {
        return;
    }
    float hover_w = 0;
    if (model == TravelModel::FIXED_WING && is_positive(state.hover_approach_m) && !selected_hover_power(hover_w)) {
        return;
    }

    float distance_m, groundspeed_ms, return_wh;
    const char *reason = estimate_return(state, travel_w, model, hover_w, distance_m, groundspeed_ms, return_wh);
    if (reason != nullptr) {
        if (message_due(_last_level != Level::CRITICAL, CRITICAL_REPEAT_S)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "REM return estimate: %s", reason);
        }
        _last_level = Level::CRITICAL;
        return;
    }

    const float remaining_wh = usable_wh - consumed_wh;
    const float safety_multiplier = 1.0 + MAX(_safe_pct.get(), 0.0) * 0.01;
    const float required_wh = (return_wh + landing_wh) * safety_multiplier;
    const float margin_pct = 100.0 * (remaining_wh - required_wh) / MAX(required_wh, 0.1);
    // the landing reserve is being spent during the landing descent,
    // so the margin and warnings no longer apply
    if (!state.landing_descent && (!_flight_min_margin_valid || margin_pct < _flight_min_margin_pct)) {
        _flight_min_margin_pct = margin_pct;
        _flight_min_margin_valid = true;
    }

#if HAL_LOGGING_ENABLED
    float current;
    if (!battery.current_amps(current, _batt_idx_in_use)) {
        current = 0;
    }
    AP::logger().WriteStreaming("REM", "TimeUS,Dist,GS,RemWh,ReqWh,RetWh,LandWh,PwrW,TrvW,Model,Mrgn,AS",
                                "smnXXXXWW-%n", "F00000000000", "QffffffffBff",
                                AP_HAL::micros64(),
                                distance_m, groundspeed_ms, remaining_wh, required_wh,
                                return_wh, landing_wh, battery.voltage(_batt_idx_in_use) * current,
                                travel_w, uint8_t(model), margin_pct, fixed_wing_return_airspeed(state));
#endif

    if (!state.landing_descent) {
        Level level = warning_level(margin_pct, WARNING_MARGIN_PCT);
        if (level < _last_level) {
            // only report an improvement once clear of the threshold,
            // so a margin near it does not alternate messages
            level = MIN(_last_level, warning_level(margin_pct - LEVEL_HYSTERESIS_PCT, WARNING_MARGIN_PCT));
        }
        report_level(level, remaining_wh, required_wh);
    }
}

namespace AP {

AP_ReturnEnergyMonitor *return_energy_monitor()
{
    return AP_ReturnEnergyMonitor::get_singleton();
}

};

#endif // AP_RETURN_ENERGY_MONITOR_ENABLED
