#include "AP_BattMonitor_config.h"

#if AP_BATTERY_SCRIPTING_ENABLED

#include "AP_BattMonitor_Scripting.h"

#define AP_BATT_MONITOR_SCRIPTING_TIMEOUT_US 5000000

bool AP_BattMonitor_Scripting::capacity_remaining_pct(uint8_t &percentage) const
{
    if (!_state.healthy) {
        return false;
    }
    if (_has_capacity_remaining_pct) {
        percentage = _capacity_remaining_pct;
        return true;
    }
    // Fall back to default implementation
    return AP_BattMonitor_Backend::capacity_remaining_pct(percentage);
}

bool AP_BattMonitor_Scripting::get_cycle_count(uint16_t &cycles) const
{
    if (!_has_cycle_count) {
        return false;
    }
    cycles = _cycle_count;
    return true;
}

bool AP_BattMonitor_Scripting::reset_remaining(float percentage)
{
    WITH_SEMAPHORE(sem);
    if (!AP_BattMonitor_Backend::reset_remaining(percentage)) {
        return false;
    }
    pending_consumed_mah = 0.0f;
    pending_consumed_wh = 0.0f;
    last_consumed_us = 0;
    return true;
}

// Called by frontend to update the state. Called at 10Hz
void AP_BattMonitor_Scripting::read()
{
    WITH_SEMAPHORE(sem);

    // Check for timeout, to prevent a faulty script from appearing healthy
    if (last_update_us == 0 || AP_HAL::micros() - last_update_us > AP_BATT_MONITOR_SCRIPTING_TIMEOUT_US) {
        _state.healthy = false;
        _state.has_time_remaining = false;
        _state.charging_state = AP_BattMonitor::ChargingState::UNKNOWN;
        _fault_bitmask = 0;
        _has_new_data = false;
        pending_consumed_mah = 0.0f;
        pending_consumed_wh = 0.0f;
        last_consumed_us = 0;
        return;
    }

    if (!_has_new_data) {
        // No new data
        return;
    }
    _has_new_data = false;

    /*
      the script can fill in voltages up to 32 cells, for mavlink reporting
      the extra cell voltages get distributed over the max of 14 for mavlink
     */
    const uint8_t cell_count = MIN(AP_BATT_MONITOR_CELLS_MAX, internal_state.cell_count);
    for (uint8_t i = 0; i < cell_count; i++) {
        _state.cell_voltages.cells[i] = internal_state.cell_voltages[i];
    }
    for (uint8_t i = cell_count; i < AP_BATT_MONITOR_CELLS_MAX; i++) {
        _state.cell_voltages.cells[i] = UINT16_MAX;
    }
    _has_cell_voltages = cell_count > 0;

    _state.voltage = internal_state.voltage;
    _has_current = !isnan(internal_state.current_amps);
    if (_has_current) {
        _state.current_amps = internal_state.current_amps;
    }
    if (!isnan(internal_state.consumed_mah)) {
        _state.consumed_mah = internal_state.consumed_mah;
    } else {
        _state.consumed_mah += pending_consumed_mah;
    }
    pending_consumed_mah = 0.0f;
    // Override integrated consumed energy with script value if it has been set
    if (!isnan(internal_state.consumed_wh)) {
        _state.consumed_wh = internal_state.consumed_wh;
    } else {
        _state.consumed_wh += pending_consumed_wh;
    }
    pending_consumed_wh = 0.0f;

    _has_temperature = !isnan(internal_state.temperature);
    if (_has_temperature) {
        _state.temperature = internal_state.temperature;
        _state.temperature_time = AP_HAL::millis();
    }

    _has_capacity_remaining_pct = internal_state.capacity_remaining_pct != UINT8_MAX;
    if (_has_capacity_remaining_pct) {
        _capacity_remaining_pct = internal_state.capacity_remaining_pct;
    }

    _has_cycle_count = internal_state.cycle_count != UINT16_MAX;
    if (_has_cycle_count) {
        _cycle_count = internal_state.cycle_count;
    }

    // Set state of health if provided
    _state.has_state_of_health_pct = internal_state.state_of_health_pct != UINT8_MAX;
    if (_state.has_state_of_health_pct) {
        _state.state_of_health_pct = internal_state.state_of_health_pct;
    }

    _state.healthy = internal_state.healthy;

    _state.has_time_remaining = _state.healthy && internal_state.time_remaining != UINT32_MAX;
    if (_state.has_time_remaining) {
        _state.time_remaining = internal_state.time_remaining;
    }

    _fault_bitmask = internal_state.fault_bitmask;
    _state.charging_state = _state.healthy ? internal_state.charging_state : AP_BattMonitor::ChargingState::UNKNOWN;

    // Update the timestamp
    _state.last_time_micros = last_update_us;
}

bool AP_BattMonitor_Scripting::handle_scripting(const BattMonitorScript_State &battmon_state)
{
    WITH_SEMAPHORE(sem);
    const uint32_t now_us = AP_HAL::micros();
    if (last_consumed_us != 0 && !isnan(battmon_state.current_amps)) {
        const uint32_t dt_us = now_us - last_consumed_us;
        if (dt_us < 2000000 && isnan(battmon_state.consumed_mah)) {
            const float mah = AP_BattMonitor_Backend::calculate_mah(battmon_state.current_amps, dt_us);
            pending_consumed_mah += mah;
            if (isnan(battmon_state.consumed_wh) && !isnan(battmon_state.voltage)) {
                pending_consumed_wh += 0.001f * mah * battmon_state.voltage;
            }
        }
    }
    if (!isnan(battmon_state.consumed_mah)) {
        pending_consumed_mah = 0.0f;
    }
    if (!isnan(battmon_state.consumed_wh)) {
        pending_consumed_wh = 0.0f;
    }
    internal_state = battmon_state;
    last_update_us = now_us;
    last_consumed_us = now_us;
    _has_new_data = true;
    return true;
}

#endif // AP_BATTERY_SCRIPTING_ENABLED
