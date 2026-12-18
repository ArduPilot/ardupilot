#pragma once

#include "AP_BattMonitor_config.h"

#if AP_BATTERY_SCRIPTING_ENABLED

#include "AP_BattMonitor_Backend.h"

class AP_BattMonitor_Scripting : public AP_BattMonitor_Backend
{
public:
    // Inherit constructor
    using AP_BattMonitor_Backend::AP_BattMonitor_Backend;

    bool has_time_remaining() const override { return _state.has_time_remaining; }
    bool has_current() const override { return _has_current; }
    bool has_consumed_energy() const override { return has_current(); }
    bool has_cell_voltages() const override { return _has_cell_voltages; }
    bool has_temperature() const override { return _has_temperature; }
    bool capacity_remaining_pct(uint8_t &percentage) const override;
    bool get_cycle_count(uint16_t &cycles) const override;
    uint32_t get_mavlink_fault_bitmask() const override { return _fault_bitmask; }

    void read() override;

    void update_resistance_estimate() override;

    bool reset_remaining(float percentage) override;

    bool handle_scripting(const BattMonitorScript_State &battmon_state) override;

protected:
    BattMonitorScript_State internal_state;
    uint32_t last_update_us;
    float pending_consumed_mah;
    float pending_consumed_wh;
    float _last_finite_voltage;
    bool _has_update;
    bool _has_last_consumed_us;
    bool _has_new_data;
    bool _pending_consumed_mah_is_absolute;
    bool _pending_consumed_wh_is_absolute;

    // Snapshotted in read() for lock-free access from main and GCS threads
    bool _has_current;
    bool _has_cell_voltages;
    bool _has_temperature;
    uint8_t _capacity_remaining_pct = UINT8_MAX;
    uint16_t _cycle_count = UINT16_MAX;
    uint32_t _fault_bitmask;

    HAL_Semaphore sem;
};

#endif // AP_BATTERY_SCRIPTING_ENABLED
