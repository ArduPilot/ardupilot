#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor_config.h>

#if AP_BATTERY_SCRIPTING_ENABLED

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BattMonitor/AP_BattMonitor_Scripting.h>

#include <memory>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static AP_BattMonitor batt_monitor{0, nullptr, nullptr};

namespace {

uint64_t sim_time_us = 1000000ULL;

void advance_us(uint64_t dt_us)
{
    sim_time_us += dt_us;
    hal.scheduler->stop_clock(sim_time_us);
}

struct ScriptingBackendFixture {
    AP_BattMonitor::BattMonitor_State state {};
    AP_BattMonitor_Params params;
    std::unique_ptr<AP_BattMonitor_Scripting> backend;

    ScriptingBackendFixture()
    {
        memset(&state.cell_voltages, 0xFF, sizeof(state.cell_voltages));
        params._pack_capacity.set(1000);
        // Match AP_BattMonitor::init(), which allocates backends from zeroed memory.
        backend.reset(NEW_NOTHROW AP_BattMonitor_Scripting(batt_monitor, state, params));
        EXPECT_NE(backend, nullptr);
    }
};

}  // namespace

TEST(AP_BattMonitor_Scripting, HighRatePulseIntegrationBeforeAndBetweenReads)
{
    ScriptingBackendFixture f;

    // High-rate updates BEFORE the first 10Hz read() must still integrate.
    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    // Three 20ms samples at 360A -> 60ms total = 6.0 mAh, 0.12 Wh at 20V.
    s.current_amps = 360.0f;
    for (int i = 0; i < 3; i++) {
        advance_us(20000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
    }

    // Return to 0A before read() runs so stale _state.current_amps would be 0A.
    advance_us(20000);
    s.current_amps = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    // Until read() drains pending deltas, _state is not mutated from Lua thread.
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    f.backend->read();
    EXPECT_TRUE(f.state.healthy);
    EXPECT_TRUE(f.backend->has_current());
    EXPECT_NEAR(f.state.consumed_mah, 6.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.12f, 1e-4f);

    // Second burst strictly between two 10Hz read() ticks (while _state.current_amps == 0A).
    s.voltage = 25.0f;
    s.current_amps = 360.0f;
    for (int i = 0; i < 3; i++) {
        advance_us(20000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
    }
    advance_us(20000);
    s.current_amps = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 12.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.12f + 0.15f, 1e-4f);

    // A gap >= 2s must not integrate a huge jump.
    advance_us(2500000);
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 12.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.27f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, NaNVoltageDoesNotPoisonConsumedWh)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = nanf("");
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    // NaN voltage with finite current must still integrate consumed_mah while
    // leaving consumed_wh finite (0.0f) rather than poisoning it to NaN.
    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_FALSE(isnan(f.state.consumed_wh));
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // Subsequent finite voltage sample resumes consumed_wh integration cleanly.
    advance_us(20000);
    s.voltage = 20.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 4.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, SameMicrosecondUpdatesNotDropped)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.voltage, 20.0f);
    EXPECT_FLOAT_EQ(f.state.current_amps, 360.0f);

    // Second update at the exact same micros() timestamp must still be applied by read().
    s.voltage = 21.5f;
    s.current_amps = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.voltage, 21.5f);
    EXPECT_FLOAT_EQ(f.state.current_amps, 0.0f);
}

TEST(AP_BattMonitor_Scripting, ResetRemainingClearsPendingDeltas)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    // Accumulate pending consumption between read() ticks.
    advance_us(50000);
    EXPECT_TRUE(f.backend->handle_scripting(s));

    // Reset to 100% before read() drains the pending delta.
    advance_us(10000);
    EXPECT_TRUE(f.backend->reset_remaining(100.0f));
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // read() must not re-apply pre-reset pending deltas.
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // First sample after reset establishes the new baseline timestamp without
    // integrating across the pre-reset interval.
    advance_us(50000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);

    // Subsequent sample integrates cleanly from the post-reset baseline.
    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, ConsumedOverrideCombinations)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    // Finite consumed_mah + NaN consumed_wh: override consumed_mah, do not auto-integrate consumed_wh.
    advance_us(50000);
    s.consumed_mah = 123.0f;
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 123.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // NaN consumed_mah + finite consumed_wh: auto-integrate consumed_mah, override consumed_wh.
    advance_us(50000);
    s.consumed_mah = nanf("");
    s.consumed_wh = 4.5f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 128.0f, 1e-3f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 4.5f);

    // Both finite: override both.
    advance_us(50000);
    s.consumed_mah = 250.0f;
    s.consumed_wh = 5.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 250.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 5.0f);
}

TEST(AP_BattMonitor_Scripting, CapacityRemainingPctGatedOnHealthAndTimeout)
{
    ScriptingBackendFixture f;

    // Before first update, monitor is unhealthy and capacity_remaining_pct fails.
    uint8_t pct = 0;
    EXPECT_FALSE(f.backend->capacity_remaining_pct(pct));

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 22.2f;
    s.capacity_remaining_pct = 75;
    s.cycle_count = 42;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    EXPECT_TRUE(f.state.healthy);
    EXPECT_TRUE(f.backend->capacity_remaining_pct(pct));
    EXPECT_EQ(pct, 75U);

    uint16_t cycles = 0;
    EXPECT_TRUE(f.backend->get_cycle_count(cycles));
    EXPECT_EQ(cycles, 42U);

    // After >5s without updates, read() marks unhealthy and capacity_remaining_pct fails.
    advance_us(5100000);
    f.backend->read();
    EXPECT_FALSE(f.state.healthy);
    EXPECT_FALSE(f.backend->capacity_remaining_pct(pct));

    // Script reporting healthy=false directly also invalidates capacity_remaining_pct.
    advance_us(100000);
    s.healthy = false;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.state.healthy);
    EXPECT_FALSE(f.backend->capacity_remaining_pct(pct));
}

TEST(AP_BattMonitor_Scripting, CellCountShrinkAndTemperatureTime)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 22.8f;
    s.cell_count = 6;
    for (uint8_t i = 0; i < 6; i++) {
        s.cell_voltages[i] = 3800 + i * 10;
    }
    s.temperature = 31.5f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    EXPECT_TRUE(f.backend->has_cell_voltages());
    for (uint8_t i = 0; i < 6; i++) {
        EXPECT_EQ(f.state.cell_voltages.cells[i], 3800U + i * 10U);
    }
    for (uint8_t i = 6; i < AP_BATT_MONITOR_CELLS_MAX; i++) {
        EXPECT_EQ(f.state.cell_voltages.cells[i], UINT16_MAX);
    }
    EXPECT_TRUE(f.backend->has_temperature());
    EXPECT_FLOAT_EQ(f.state.temperature, 31.5f);
    EXPECT_EQ(f.state.temperature_time, AP_HAL::millis());
    const uint32_t first_temp_ms = f.state.temperature_time;

    // Shrink cell_count from 6 to 4 and update temperature later.
    advance_us(250000);
    s.cell_count = 4;
    s.temperature = 32.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    EXPECT_TRUE(f.backend->has_cell_voltages());
    for (uint8_t i = 0; i < 4; i++) {
        EXPECT_EQ(f.state.cell_voltages.cells[i], 3800U + i * 10U);
    }
    for (uint8_t i = 4; i < AP_BATT_MONITOR_CELLS_MAX; i++) {
        EXPECT_EQ(f.state.cell_voltages.cells[i], UINT16_MAX);
    }
    EXPECT_GT(f.state.temperature_time, first_temp_ms);
    EXPECT_EQ(f.state.temperature_time, AP_HAL::millis());

    // Shrink cell_count to 0 clears all cell slots and clears has_cell_voltages().
    advance_us(100000);
    s.cell_count = 0;
    s.temperature = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    EXPECT_FALSE(f.backend->has_cell_voltages());
    EXPECT_FALSE(f.backend->has_temperature());
    for (uint8_t i = 0; i < AP_BATT_MONITOR_CELLS_MAX; i++) {
        EXPECT_EQ(f.state.cell_voltages.cells[i], UINT16_MAX);
    }
}

#endif // AP_BATTERY_SCRIPTING_ENABLED

AP_GTEST_MAIN()
