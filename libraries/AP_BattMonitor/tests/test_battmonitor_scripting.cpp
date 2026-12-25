#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor_config.h>

#if AP_BATTERY_SCRIPTING_ENABLED

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BattMonitor/AP_BattMonitor_Scripting.h>
#if AP_BATTERY_SUM_ENABLED
#include <AP_BattMonitor/AP_BattMonitor_Sum.h>
#endif

#include <memory>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

class TestBattMonitor : public AP_BattMonitor {
public:
    using AP_BattMonitor::AP_BattMonitor;

    void set_type(uint8_t instance, Type t)
    {
        _params[instance]._type.set(t);
    }

    void set_pack_capacity(uint8_t instance, int32_t mah)
    {
        _params[instance]._pack_capacity.set(mah);
    }
};

static TestBattMonitor batt_monitor{0, nullptr, nullptr};

namespace {

uint64_t sim_time_us = 1000000ULL;

void advance_us(uint64_t dt_us)
{
    sim_time_us += dt_us;
    hal.scheduler->stop_clock(sim_time_us);
}

void init_frontend()
{
    static bool initialized = false;
    if (initialized) {
        return;
    }
    batt_monitor.set_type(0, AP_BattMonitor::Type::Scripting);
    batt_monitor.set_pack_capacity(0, 2000);
#if AP_BATTERY_SUM_ENABLED
    batt_monitor.set_type(1, AP_BattMonitor::Type::NONE);
    batt_monitor.set_type(2, AP_BattMonitor::Type::Scripting);
    batt_monitor.set_pack_capacity(2, 2000);
#endif
    batt_monitor.init();
    initialized = true;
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
    EXPECT_TRUE(isnan(f.state.voltage));

    // NaN voltage with finite current must still integrate consumed_mah while
    // leaving consumed_wh finite (0.0f) rather than poisoning it to NaN.
    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isnan(f.state.voltage));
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

TEST(AP_BattMonitor_Scripting, NonFiniteInputsDoNotPoisonAccumulators)
{
    ScriptingBackendFixture f;

    // Establish a finite baseline with non-zero consumption and temperature.
    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    s.temperature = 25.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);
    EXPECT_TRUE(f.backend->has_temperature());
    EXPECT_FLOAT_EQ(f.state.temperature, 25.0f);

    // +inf voltage with 0A current must not produce 0 * inf = NaN in consumed_wh.
    advance_us(20000);
    s.voltage = INFINITY;
    s.current_amps = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isnan(f.state.voltage));
    EXPECT_TRUE(isfinite(f.state.consumed_mah));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // -inf voltage with finite current still integrates mAh without poisoning Wh.
    advance_us(20000);
    s.voltage = -INFINITY;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isnan(f.state.voltage));
    EXPECT_NEAR(f.state.consumed_mah, 4.0f, 1e-3f);
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // +inf current with dt_us == 0 must not produce inf * 0 = NaN, and clears has_current().
    s.voltage = 20.0f;
    s.current_amps = INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_current());
    EXPECT_TRUE(isfinite(f.state.consumed_mah));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_mah, 4.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // -inf current with dt_us > 0 must not poison accumulators.
    advance_us(20000);
    s.current_amps = -INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_current());
    EXPECT_TRUE(isfinite(f.state.consumed_mah));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_mah, 4.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // Non-finite temperature clears has_temperature() without overwriting last finite value.
    advance_us(20000);
    s.current_amps = 0.0f;
    s.temperature = INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_temperature());
    EXPECT_FLOAT_EQ(f.state.temperature, 25.0f);

    advance_us(20000);
    s.temperature = -INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_temperature());
    EXPECT_FLOAT_EQ(f.state.temperature, 25.0f);

    // Non-finite consumed_mah / consumed_wh must not overwrite state with +-inf.
    advance_us(20000);
    s.temperature = 26.0f;
    s.current_amps = 0.0f;
    s.consumed_mah = INFINITY;
    s.consumed_wh = -INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.backend->has_temperature());
    EXPECT_FLOAT_EQ(f.state.temperature, 26.0f);
    EXPECT_TRUE(isfinite(f.state.consumed_mah));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_mah, 4.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    advance_us(20000);
    s.current_amps = 360.0f;
    s.consumed_mah = -INFINITY;
    s.consumed_wh = INFINITY;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 6.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.08f, 1e-4f);

    // Subsequent finite auto sample recovers cleanly.
    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.backend->has_current());
    EXPECT_NEAR(f.state.consumed_mah, 8.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.12f, 1e-4f);

    // Non-finite voltage publishes NaN to _state.voltage, while
    // reset_remaining() falls back to the last finite voltage so consumed_wh
    // stays finite instead of becoming NaN.
    advance_us(20000);
    s.voltage = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isnan(f.state.voltage));
    EXPECT_TRUE(f.backend->reset_remaining(50.0f));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_wh, 10.0f, 1e-4f);
    const float reset_wh = f.state.consumed_wh;

    advance_us(20000);
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_FLOAT_EQ(f.state.consumed_wh, reset_wh);

    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_NEAR(f.state.consumed_wh, reset_wh + 0.04f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, LowVoltageFollowedByNaNDoesNotTriggerVoltageFailsafe)
{
    ScriptingBackendFixture f;
    f.params._low_voltage.set(11.0f);
    f.params._critical_voltage.set(10.0f);
    f.params._low_voltage_timeout.set(10);
    f.params._low_capacity.set(100);

    auto step_read = [&]() {
        f.backend->read();
        if (f.state.healthy) {
            f.state.last_healthy_ms = AP_HAL::millis();
        }
        f.backend->update_resistance_estimate();
        return f.backend->update_failsafes();
    };

    // Case 1: one low-voltage sample followed by NaN samples past BATT_LOW_TIMER.
    advance_us(1000000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 10.5f;
    s.current_amps = 10.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::None);
    EXPECT_NE(f.state.low_voltage_start_ms, 0U);

    s.voltage = nanf("");
    for (int i = 0; i < 12; i++) {
        advance_us(1000000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
        EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::None);
        EXPECT_EQ(f.state.low_voltage_start_ms, 0U);
        EXPECT_EQ(f.state.critical_voltage_start_ms, 0U);
        EXPECT_TRUE(isnan(f.state.voltage));
    }

    // Case 2: one critical-voltage sample followed by NaN samples past BATT_LOW_TIMER.
    advance_us(1000000);
    s.voltage = 9.5f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::None);
    EXPECT_NE(f.state.critical_voltage_start_ms, 0U);

    s.voltage = nanf("");
    for (int i = 0; i < 12; i++) {
        advance_us(1000000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
        EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::None);
        EXPECT_EQ(f.state.critical_voltage_start_ms, 0U);
        EXPECT_TRUE(isnan(f.state.voltage));
    }

    // Case 3: subsequent real low-voltage samples restart BATT_LOW_TIMER fresh.
    s.voltage = 10.5f;
    for (int i = 0; i < 6; i++) {
        advance_us(1000000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
        EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::None);
    }
    AP_BattMonitor::Failsafe fs = AP_BattMonitor::Failsafe::None;
    for (int i = 0; i < 6; i++) {
        advance_us(1000000);
        EXPECT_TRUE(f.backend->handle_scripting(s));
        fs = step_read();
    }
    EXPECT_EQ(fs, AP_BattMonitor::Failsafe::Low);

    // Case 4: capacity failsafe still fires while voltage is NaN.
    advance_us(1000000);
    s.voltage = nanf("");
    s.consumed_mah = 950.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    EXPECT_EQ(step_read(), AP_BattMonitor::Failsafe::Low);
    EXPECT_EQ(f.state.low_voltage_start_ms, 0U);

    // Case 5: reset_remaining() while voltage is NaN still keeps consumed_wh finite.
    EXPECT_TRUE(f.backend->reset_remaining(50.0f));
    EXPECT_TRUE(isfinite(f.state.consumed_wh));
    EXPECT_GT(f.state.consumed_wh, 0.0f);

    // Case 6: SagCompensated failsafe source also clears voltage timer on NaN.
    {
        ScriptingBackendFixture sag;
        sag.params._low_voltage.set(11.0f);
        sag.params._critical_voltage.set(10.0f);
        sag.params._low_voltage_timeout.set(10);
        sag.params._failsafe_voltage_source.set(AP_BattMonitor_Params::BattMonitor_LowVoltageSource_SagCompensated);
        sag.params._arming_minimum_voltage.set(12.0f);

        auto sag_step = [&]() {
            sag.backend->read();
            if (sag.state.healthy) {
                sag.state.last_healthy_ms = AP_HAL::millis();
            }
            sag.backend->update_resistance_estimate();
            return sag.backend->update_failsafes();
        };

        advance_us(1000000);
        BattMonitorScript_State ss {};
        ss.healthy = true;
        ss.voltage = 10.5f;
        ss.current_amps = 10.0f;
        EXPECT_TRUE(sag.backend->handle_scripting(ss));
        EXPECT_EQ(sag_step(), AP_BattMonitor::Failsafe::None);
        EXPECT_NE(sag.state.low_voltage_start_ms, 0U);

        ss.voltage = nanf("");
        for (int i = 0; i < 12; i++) {
            advance_us(1000000);
            EXPECT_TRUE(sag.backend->handle_scripting(ss));
            EXPECT_EQ(sag_step(), AP_BattMonitor::Failsafe::None);
            EXPECT_EQ(sag.state.low_voltage_start_ms, 0U);
            EXPECT_TRUE(isnan(sag.state.voltage));
            EXPECT_FLOAT_EQ(sag.state.voltage_resting_estimate, 0.0f);
        }

        // Case 7: arming_checks() does not reject NaN voltage as below minimum.
        char buf[64] {};
        EXPECT_TRUE(sag.backend->arming_checks(buf, sizeof(buf)));
    }

    // Case 8: reset_remaining() on a fixture that has only seen NaN voltage stays finite at 0.0f.
    {
        ScriptingBackendFixture only_nan;
        advance_us(100000);
        BattMonitorScript_State ns {};
        ns.healthy = true;
        ns.voltage = nanf("");
        ns.current_amps = 10.0f;
        EXPECT_TRUE(only_nan.backend->handle_scripting(ns));
        only_nan.backend->read();
        EXPECT_TRUE(isnan(only_nan.state.voltage));
        EXPECT_TRUE(only_nan.backend->reset_remaining(50.0f));
        EXPECT_TRUE(isfinite(only_nan.state.consumed_wh));
        EXPECT_FLOAT_EQ(only_nan.state.consumed_wh, 0.0f);
    }
}

#if AP_BATTERY_SUM_ENABLED
TEST(AP_BattMonitor_Scripting, SumLowVoltageFollowedByNaNDoesNotTriggerVoltageFailsafe)
{
    init_frontend();

    AP_BattMonitor::BattMonitor_State sum_state {};
    AP_BattMonitor_Params sum_params;
    sum_params._low_voltage.set(19.0f);
    sum_params._critical_voltage.set(18.0f);
    sum_params._low_voltage_timeout.set(2);
    // Instance 1 is NONE in init_frontend(), so default _sum_mask=0 sums strictly instance 2.
    std::unique_ptr<AP_BattMonitor_Sum> sum_backend(NEW_NOTHROW AP_BattMonitor_Sum(batt_monitor, sum_state, sum_params, 1));
    ASSERT_NE(sum_backend, nullptr);

    auto step_sum = [&]() {
        batt_monitor.read();
        sum_backend->read();
        if (sum_state.healthy) {
            sum_state.last_healthy_ms = AP_HAL::millis();
        }
        sum_backend->update_resistance_estimate();
        return sum_backend->update_failsafes();
    };

    // Step 1: one low sample (17.5 V) arms the Sum monitor's voltage failsafe timers.
    advance_us(200000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 17.5f;
    s.current_amps = 10.0f;
    EXPECT_TRUE(batt_monitor.handle_scripting(2, s));
    EXPECT_EQ(step_sum(), AP_BattMonitor::Failsafe::None);
    EXPECT_TRUE(sum_state.healthy);
    EXPECT_FLOAT_EQ(sum_state.voltage, 17.5f);
    EXPECT_NE(sum_state.low_voltage_start_ms, 0U);
    EXPECT_NE(sum_state.critical_voltage_start_ms, 0U);

    // Step 2: healthy NaN samples with fresh current must propagate NaN through
    // AP_BattMonitor::voltage() (so Sum and Plane watt checks do not see 17.5 V).
    s.voltage = nanf("");
    s.current_amps = 21.0f;
    for (int i = 0; i < 15; i++) {
        advance_us(200000);
        EXPECT_TRUE(batt_monitor.handle_scripting(2, s));
        EXPECT_EQ(step_sum(), AP_BattMonitor::Failsafe::None);
        EXPECT_TRUE(batt_monitor.healthy(2));
        EXPECT_TRUE(isnan(batt_monitor.voltage(2)));
        EXPECT_TRUE(sum_state.healthy);
        EXPECT_TRUE(isnan(sum_state.voltage));
        EXPECT_EQ(sum_state.low_voltage_start_ms, 0U);
        EXPECT_EQ(sum_state.critical_voltage_start_ms, 0U);
    }

    // Step 3: positive control — real sustained 17.5 V samples fire Critical after BATT_LOW_TIMER.
    s.voltage = 17.5f;
    AP_BattMonitor::Failsafe fs = AP_BattMonitor::Failsafe::None;
    for (int i = 0; i < 15; i++) {
        advance_us(200000);
        EXPECT_TRUE(batt_monitor.handle_scripting(2, s));
        fs = step_sum();
    }
    EXPECT_FLOAT_EQ(sum_state.voltage, 17.5f);
    EXPECT_EQ(fs, AP_BattMonitor::Failsafe::Critical);
}
#endif // AP_BATTERY_SUM_ENABLED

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

TEST(AP_BattMonitor_Scripting, AutoExplicitAutoWithinReadInterval)
{
    ScriptingBackendFixture f;
    f.params._low_capacity.set(200);

    // Establish initial healthy state at 0 mAh / 0 Wh.
    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    f.state.last_healthy_ms = AP_HAL::millis();
    EXPECT_EQ(f.backend->update_failsafes(), AP_BattMonitor::Failsafe::None);

    // Within one read() interval: auto -> explicit -> auto for both mAh and Wh.
    // The explicit baseline must survive the following auto sample and carry
    // subsequent deltas so low-capacity failsafe triggers on read().
    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = 810.0f;
    s.consumed_wh = 16.2f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.voltage = 25.0f;
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    f.state.last_healthy_ms = AP_HAL::millis();
    EXPECT_NEAR(f.state.consumed_mah, 812.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 16.25f, 1e-4f);
    EXPECT_EQ(f.backend->update_failsafes(), AP_BattMonitor::Failsafe::Low);

    // Multiple explicit baselines interleaved with auto samples in one read() interval:
    // latest explicit baseline plus only the deltas after it must win.
    advance_us(20000);
    s.voltage = 20.0f;
    s.consumed_mah = 850.0f;
    s.consumed_wh = 17.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = 900.0f;
    s.consumed_wh = 18.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 902.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 18.04f, 1e-4f);

    // Independent mAh and Wh baselines within one read() interval:
    // explicit mAh + NaN Wh, then NaN mAh + explicit Wh, then auto both.
    advance_us(20000);
    s.consumed_mah = 400.0f;
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = 9.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 404.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 9.04f, 1e-4f);

    // auto -> explicit(mAh only, Wh=NaN) -> auto within one read() interval:
    // mAh replaces from 500 + 2 = 502 while Wh keeps both prior (+0.04) and post (+0.04)
    // auto deltas onto 9.04 = 9.12 without being wiped or overwritten.
    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = 500.0f;
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 502.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 9.12f, 1e-4f);

    // Symmetric auto -> explicit(Wh only, mAh=NaN) -> auto within one read() interval:
    // mAh keeps integrating all three 20ms steps (502 + 2 + 2 + 2 = 508) while
    // Wh replaces from 12.0 + 0.04 = 12.04.
    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = 12.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 508.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 12.04f, 1e-4f);

    // Pure-auto read() cycle immediately after an explicit-both read() must add
    // deltas onto the applied totals (verifying both absolute flags were cleared).
    advance_us(20000);
    s.consumed_mah = 520.0f;
    s.consumed_wh = 13.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 520.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 13.0f);

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 522.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 13.04f, 1e-4f);

    // Timeout in read() must drop any queued explicit baselines so a later auto
    // sample does not resurrect stale pre-timeout totals.
    advance_us(20000);
    s.consumed_mah = 777.0f;
    s.consumed_wh = 15.5f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(5100000);
    f.backend->read();
    EXPECT_FALSE(f.state.healthy);
    EXPECT_NEAR(f.state.consumed_mah, 522.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 13.04f, 1e-4f);

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.state.healthy);
    EXPECT_NEAR(f.state.consumed_mah, 522.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 13.04f, 1e-4f);

    // Explicit 0.0f baseline -> auto from non-zero state must replace with 0 + delta
    // rather than adding onto the previous totals.
    advance_us(20000);
    s.consumed_mah = 0.0f;
    s.consumed_wh = 0.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(20000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));

    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // Explicit baseline on the very first sample followed by an auto sample
    // before the first read() must also preserve baseline + delta.
    ScriptingBackendFixture f2;
    advance_us(100000);
    BattMonitorScript_State s2 {};
    s2.healthy = true;
    s2.voltage = 20.0f;
    s2.current_amps = 360.0f;
    s2.consumed_mah = 150.0f;
    s2.consumed_wh = 3.0f;
    EXPECT_TRUE(f2.backend->handle_scripting(s2));

    advance_us(20000);
    s2.consumed_mah = nanf("");
    s2.consumed_wh = nanf("");
    EXPECT_TRUE(f2.backend->handle_scripting(s2));

    f2.backend->read();
    EXPECT_NEAR(f2.state.consumed_mah, 152.0f, 1e-3f);
    EXPECT_NEAR(f2.state.consumed_wh, 3.04f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, ResetRemainingClearsQueuedExplicitTotal)
{
    ScriptingBackendFixture f;

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();

    // Queue explicit totals before read(), then reset remaining to 100%.
    advance_us(20000);
    s.consumed_mah = 600.0f;
    s.consumed_wh = 12.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(10000);
    EXPECT_TRUE(f.backend->reset_remaining(100.0f));
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // read() must not re-apply the pre-reset queued explicit totals.
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 0.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 0.0f);

    // Same check for a partial reset (50% of 1000 mAh at 20V -> 500 mAh / 10 Wh),
    // followed by clean post-reset auto integration.
    advance_us(20000);
    s.consumed_mah = 800.0f;
    s.consumed_wh = 16.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    EXPECT_TRUE(f.backend->reset_remaining(50.0f));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 500.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 10.0f);

    advance_us(50000);
    s.consumed_mah = nanf("");
    s.consumed_wh = nanf("");
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FLOAT_EQ(f.state.consumed_mah, 500.0f);
    EXPECT_FLOAT_EQ(f.state.consumed_wh, 10.0f);

    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 502.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 10.04f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, MicrosWrapAroundZeroDoesNotDropPendingBatch)
{
    ScriptingBackendFixture f;

    // Position the monotonic 64-bit clock 20ms before the next 32-bit micros() wrap.
    const uint64_t next_wrap_us = ((sim_time_us >> 32) + 1ULL) << 32;
    advance_us((next_wrap_us - 20000ULL) - sim_time_us);

    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 20.0f;
    s.current_amps = 360.0f;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.state.healthy);

    // Sample landing exactly on AP_HAL::micros() == 0 must integrate and must
    // not be treated as a timeout by read().
    advance_us(20000);
    EXPECT_EQ(AP_HAL::micros(), 0U);
    EXPECT_TRUE(f.backend->handle_scripting(s));

    advance_us(10000);
    f.backend->read();
    EXPECT_TRUE(f.state.healthy);
    EXPECT_NEAR(f.state.consumed_mah, 2.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.04f, 1e-4f);

    // Subsequent sample after the wrap must continue integrating across 0.
    advance_us(20000);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_NEAR(f.state.consumed_mah, 5.0f, 1e-3f);
    EXPECT_NEAR(f.state.consumed_wh, 0.10f, 1e-4f);
}

TEST(AP_BattMonitor_Scripting, CapacityRemainingPctGatedOnHealthAndTimeout)
{
    ScriptingBackendFixture f;

    // Before first update, monitor is unhealthy and capacity_remaining_pct / get_cycle_count fail.
    uint8_t pct = 0;
    uint16_t cycles = 0;
    EXPECT_FALSE(f.backend->capacity_remaining_pct(pct));
    EXPECT_FALSE(f.backend->get_cycle_count(cycles));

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

TEST(AP_BattMonitor_Scripting, TimeRemainingFaultBitmaskAndChargingState)
{
    ScriptingBackendFixture f;

    // Defaults before any script update.
    EXPECT_FALSE(f.backend->has_time_remaining());
    EXPECT_FALSE(f.state.has_time_remaining);
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), 0U);
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::UNKNOWN);

    // Default-constructed BattMonitorScript_State leaves time_remaining invalid,
    // fault_bitmask zero, and charging_state UNKNOWN.
    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 22.2f;
    EXPECT_EQ(s.time_remaining, UINT32_MAX);
    EXPECT_EQ(s.fault_bitmask, 0U);
    EXPECT_EQ(s.charging_state, AP_BattMonitor::ChargingState::UNKNOWN);

    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_time_remaining());
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), 0U);
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::UNKNOWN);

    // Populate all three fields.
    const uint32_t faults = MAV_BATTERY_FAULT_OVER_TEMPERATURE | MAV_BATTERY_FAULT_OVER_CURRENT;
    advance_us(100000);
    s.time_remaining = 900;
    s.fault_bitmask = faults;
    s.charging_state = AP_BattMonitor::ChargingState::DISCHARGING;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.backend->has_time_remaining());
    EXPECT_EQ(f.state.time_remaining, 900U);
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), faults);
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::DISCHARGING);

    // Actively reporting healthy=false with faults preserves fault_bitmask
    // while clearing time_remaining and charging_state.
    advance_us(100000);
    s.healthy = false;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.state.healthy);
    EXPECT_FALSE(f.backend->has_time_remaining());
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::UNKNOWN);
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), faults);

    // Switching back to healthy + CHARGING and clearing faults/time_remaining.
    advance_us(100000);
    s.healthy = true;
    s.time_remaining = UINT32_MAX;
    s.fault_bitmask = 0;
    s.charging_state = AP_BattMonitor::ChargingState::CHARGING;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_time_remaining());
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), 0U);
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::CHARGING);

    // Values up to INT32_MAX are valid; values above INT32_MAX would serialize
    // as negative seconds in MAVLink's signed BATTERY_STATUS.time_remaining.
    advance_us(100000);
    s.time_remaining = static_cast<uint32_t>(INT32_MAX);
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.backend->has_time_remaining());
    EXPECT_EQ(f.state.time_remaining, static_cast<uint32_t>(INT32_MAX));

    advance_us(100000);
    s.time_remaining = static_cast<uint32_t>(INT32_MAX) + 1U;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_FALSE(f.backend->has_time_remaining());

    // Explicit 0s remaining is a valid value (distinct from > INT32_MAX invalid),
    // and non-zero faults set before timeout must be cleared on timeout.
    advance_us(100000);
    s.time_remaining = 0;
    s.fault_bitmask = faults;
    s.charging_state = AP_BattMonitor::ChargingState::IDLE;
    EXPECT_TRUE(f.backend->handle_scripting(s));
    f.backend->read();
    EXPECT_TRUE(f.backend->has_time_remaining());
    EXPECT_EQ(f.state.time_remaining, 0U);
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), faults);
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::IDLE);

    // Timeout invalidates time_remaining, resets charging_state to UNKNOWN,
    // and clears stale fault_bitmask.
    advance_us(5100000);
    f.backend->read();
    EXPECT_FALSE(f.state.healthy);
    EXPECT_FALSE(f.backend->has_time_remaining());
    EXPECT_EQ(f.state.charging_state, AP_BattMonitor::ChargingState::UNKNOWN);
    EXPECT_EQ(f.backend->get_mavlink_fault_bitmask(), 0U);
}

TEST(AP_BattMonitor_Scripting, FrontendMavlinkStatusIntegration)
{
    init_frontend();

    advance_us(100000);
    BattMonitorScript_State s {};
    s.healthy = true;
    s.voltage = 24.0f;
    s.time_remaining = 1234;
    s.charging_state = AP_BattMonitor::ChargingState::CHARGING;
    EXPECT_TRUE(batt_monitor.handle_scripting(0, s));
    batt_monitor.read();

    uint32_t time_rem = 0;
    EXPECT_TRUE(batt_monitor.time_remaining(time_rem, 0));
    EXPECT_EQ(time_rem, 1234U);
    EXPECT_EQ(batt_monitor.get_charging_state(0), AP_BattMonitor::ChargingState::CHARGING);
    EXPECT_EQ(batt_monitor.get_mavlink_fault_bitmask(0), 0U);
    EXPECT_EQ(batt_monitor.get_mavlink_charge_state(0), MAV_BATTERY_CHARGE_STATE_CHARGING);

    // Faults take precedence over CHARGING and report MAV_BATTERY_CHARGE_STATE_UNHEALTHY.
    advance_us(100000);
    s.fault_bitmask = MAV_BATTERY_FAULT_CELL_FAIL;
    EXPECT_TRUE(batt_monitor.handle_scripting(0, s));
    batt_monitor.read();
    EXPECT_EQ(batt_monitor.get_mavlink_fault_bitmask(0), uint32_t(MAV_BATTERY_FAULT_CELL_FAIL));
    EXPECT_EQ(batt_monitor.get_mavlink_charge_state(0), MAV_BATTERY_CHARGE_STATE_UNHEALTHY);

    // Clearing fault and switching to DISCHARGING reports MAV_BATTERY_CHARGE_STATE_OK.
    advance_us(100000);
    s.fault_bitmask = 0;
    s.charging_state = AP_BattMonitor::ChargingState::DISCHARGING;
    EXPECT_TRUE(batt_monitor.handle_scripting(0, s));
    batt_monitor.read();
    EXPECT_EQ(batt_monitor.get_charging_state(0), AP_BattMonitor::ChargingState::DISCHARGING);
    EXPECT_EQ(batt_monitor.get_mavlink_charge_state(0), MAV_BATTERY_CHARGE_STATE_OK);

    // Set fault before timeout so timeout clearing of stale fault_bitmask is verified end-to-end.
    advance_us(100000);
    s.fault_bitmask = MAV_BATTERY_FAULT_CELL_FAIL;
    EXPECT_TRUE(batt_monitor.handle_scripting(0, s));
    batt_monitor.read();
    EXPECT_EQ(batt_monitor.get_mavlink_fault_bitmask(0), uint32_t(MAV_BATTERY_FAULT_CELL_FAIL));

    // Timeout clears time_remaining and fault_bitmask, and reports MAV_BATTERY_CHARGE_STATE_UNHEALTHY.
    advance_us(5100000);
    batt_monitor.read();
    EXPECT_FALSE(batt_monitor.time_remaining(time_rem, 0));
    EXPECT_EQ(batt_monitor.get_charging_state(0), AP_BattMonitor::ChargingState::UNKNOWN);
    EXPECT_EQ(batt_monitor.get_mavlink_fault_bitmask(0), 0U);
    EXPECT_EQ(batt_monitor.get_mavlink_charge_state(0), MAV_BATTERY_CHARGE_STATE_UNHEALTHY);
}

#endif // AP_BATTERY_SCRIPTING_ENABLED

AP_GTEST_MAIN()
