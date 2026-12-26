#pragma once

#include "AP_BattMonitor_config.h"

#if AP_BATTERY_SCRIPTING_ENABLED

#include "AP_BattMonitor_Backend.h"

class AP_BattMonitor_Scripting : public AP_BattMonitor_Backend
{
public:
    // Inherit constructor
    using AP_BattMonitor_Backend::AP_BattMonitor_Backend;

    bool has_current() const override WARN_IF_UNUSED { return last_update_us != 0 && !isnan(internal_state.current_amps); }
    bool has_consumed_energy() const override WARN_IF_UNUSED { return has_current(); }
    bool has_cell_voltages() const override WARN_IF_UNUSED { return internal_state.cell_count > 0; }
    bool has_temperature() const override WARN_IF_UNUSED { return last_update_us != 0 && !isnan(internal_state.temperature); }
    bool capacity_remaining_pct(uint8_t &percentage) const override WARN_IF_UNUSED;
    bool get_cycle_count(uint16_t &cycles) const override WARN_IF_UNUSED;

    void read() override;

    bool handle_scripting(const BattMonitorScript_State &battmon_state) override WARN_IF_UNUSED;

protected:
    BattMonitorScript_State internal_state;
    uint32_t last_update_us;

    HAL_Semaphore sem;
};

#endif // AP_BATTERY_SCRIPTING_ENABLED
