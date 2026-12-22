/*
  Unit tests for JitterCorrection.
 */

#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_RTC/JitterCorrection.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// Constant offset with positive transport jitter must stay anchored at
// the minimum observed lag and never jump ahead of local time.
TEST(JitterCorrection, ConstantOffsetWithPositiveJitter)
{
    static JitterCorrection jc;
    const uint64_t period_us = 200000ULL;
    const uint64_t base_offset_us = 50000ULL;

    for (uint32_t i = 0; i < 400; i++) {
        const uint64_t offboard_us = i * period_us;
        // Deterministic positive jitter peaking at 40ms, hitting 0 regularly
        const uint64_t jitter_us = (i % 10 == 0) ? 0ULL : ((i * 7331ULL) % 40000ULL);
        const uint64_t local_us = offboard_us + base_offset_us + jitter_us;
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);

        EXPECT_LE(est_us, local_us);
        if (i > 0) {
            // Estimated offset should remain tightly anchored near base_offset_us
            const int64_t est_offset_us = int64_t(est_us) - int64_t(offboard_us);
            EXPECT_GE(est_offset_us, int64_t(base_offset_us) - 100);
            EXPECT_LE(est_offset_us, int64_t(base_offset_us) + 1000);
        }
    }
}

// Reproduces issue #20566: 5Hz GPS with MCU clock running ~0.675% faster
// (+135ms per 20s / +1350us per 200ms sample). After converging over two
// windows, output deltas must remain smooth (no ~336ms step spikes) and
// the corrected timestamp must stay well within the 50ms lag margin.
TEST(JitterCorrection, SteadyPositiveDriftSmooth)
{
    static JitterCorrection jc;
    const uint64_t period_us = 200000ULL;
    const uint64_t base_offset_us = 600000ULL;
    const uint64_t drift_per_sample_us = 1350ULL;

    uint64_t prev_est_us = 0;
    for (uint32_t i = 0; i < 600; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t local_us = offboard_us + base_offset_us + (i * drift_per_sample_us);
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);

        EXPECT_LE(est_us, local_us);
        if (i > 0) {
            const int64_t delta_us = int64_t(est_us) - int64_t(prev_est_us);
            // Must never exceed the 245ms frame-timing threshold at 5Hz
            EXPECT_LE(delta_us, 240000);
            EXPECT_GE(delta_us, 195000);
        }
        if (i >= 220) {
            // Once drift is learned and caught up, deltas stay smooth
            // and lag stays well below 50ms
            const int64_t delta_us = int64_t(est_us) - int64_t(prev_est_us);
            EXPECT_LE(delta_us, 210000);
            const int64_t lag_us = int64_t(local_us) - int64_t(est_us);
            EXPECT_LE(lag_us, 5000);
        }
        prev_est_us = est_us;
    }
}

// Steady negative drift (MCU slower than offboard) should track smoothly
// downward without falling behind or producing future timestamps.
TEST(JitterCorrection, SteadyNegativeDrift)
{
    static JitterCorrection jc;
    const uint64_t period_us = 200000ULL;
    const int64_t base_offset_us = 600000;
    const int64_t drift_per_sample_us = -1350;

    uint64_t prev_est_us = 0;
    for (uint32_t i = 0; i < 400; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t local_us = uint64_t(int64_t(offboard_us) + base_offset_us + (int64_t(i) * drift_per_sample_us));
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);

        EXPECT_EQ(est_us, local_us);
        if (i > 0) {
            const int64_t delta_us = int64_t(est_us) - int64_t(prev_est_us);
            EXPECT_EQ(delta_us, int64_t(period_us) + drift_per_sample_us);
        }
        prev_est_us = est_us;
    }
}

// A real transport stall exceeding 50ms must still report lag accurately
// (not be masked immediately), and a stall beyond max_lag_ms must clamp.
TEST(JitterCorrection, RealTransportStallPreservedAndClamped)
{
    static JitterCorrection jc(500, 100);
    const uint64_t period_us = 200000ULL;
    const uint64_t base_offset_us = 50000ULL;

    // Warm up cleanly for 150 samples
    for (uint32_t i = 0; i < 150; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t local_us = offboard_us + base_offset_us;
        jc.correct_offboard_timestamp_usec(offboard_us, local_us);
    }

    // Inject a 300ms transport stall for 10 samples
    for (uint32_t i = 150; i < 160; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t local_us = offboard_us + base_offset_us + 300000ULL;
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);
        EXPECT_EQ(int64_t(local_us) - int64_t(est_us), 300000);
    }

    // Inject a 700ms stall: must clamp lag at max_lag_ms (500ms)
    const uint64_t offboard_us = 160 * period_us;
    const uint64_t local_us = offboard_us + base_offset_us + 700000ULL;
    const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);
    EXPECT_EQ(int64_t(local_us) - int64_t(est_us), 500000);
}

// A full window of temporary congestion followed by recovery must snap
// back down immediately and clear any elevated drift estimate.
TEST(JitterCorrection, TransientCongestionRecovery)
{
    static JitterCorrection jc(500, 100);
    const uint64_t period_us = 200000ULL;
    const uint64_t base_offset_us = 50000ULL;

    // Window 0: clean
    for (uint32_t i = 0; i < 100; i++) {
        const uint64_t offboard_us = i * period_us;
        jc.correct_offboard_timestamp_usec(offboard_us, offboard_us + base_offset_us);
    }
    // Window 1: sustained +80ms congestion
    for (uint32_t i = 100; i < 200; i++) {
        const uint64_t offboard_us = i * period_us;
        jc.correct_offboard_timestamp_usec(offboard_us, offboard_us + base_offset_us + 80000ULL);
    }
    // Window 2-3: congestion clears; must recover cleanly
    for (uint32_t i = 200; i < 400; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t local_us = offboard_us + base_offset_us;
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);
        EXPECT_LE(est_us, local_us);
        if (i >= 300) {
            EXPECT_EQ(est_us, local_us);
        }
    }
}

// Also verify the millisecond wrapper handles positive drift smoothly.
TEST(JitterCorrection, MillisecondWrapperPositiveDrift)
{
    static JitterCorrection jc;
    const uint32_t period_ms = 200;
    const uint32_t base_offset_ms = 600;

    uint32_t prev_est_ms = 0;
    for (uint32_t i = 0; i < 500; i++) {
        const uint32_t offboard_ms = i * period_ms;
        // ~1.35ms drift per sample
        const uint32_t local_ms = offboard_ms + base_offset_ms + ((i * 135) / 100);
        const uint32_t est_ms = jc.correct_offboard_timestamp_msec(offboard_ms, local_ms);

        EXPECT_LE(est_ms, local_ms);
        if (i > 0) {
            const int32_t delta_ms = int32_t(est_ms) - int32_t(prev_est_ms);
            EXPECT_LE(delta_ms, 240);
            EXPECT_GE(delta_ms, 195);
        }
        if (i >= 220) {
            const int32_t delta_ms = int32_t(est_ms) - int32_t(prev_est_ms);
            EXPECT_LE(delta_ms, 210);
        }
        prev_est_ms = est_ms;
    }
}

// Reproduces KebniSensAItionExternalIMU: a permanent +220ms offset step
// mid-window (e.g. from pseudo-itow rounding across a startup pause).
// After the second convergence window sees the new offset, catch-up must
// finish within a few samples (not 20s) without exceeding 245ms deltas.
TEST(JitterCorrection, LargeOneTimeStepRecoversQuickly)
{
    static JitterCorrection jc(500, 100);
    const uint64_t period_us = 200000ULL;
    const uint64_t base_offset_us = 36000ULL;
    const uint64_t step_offset_us = 220000ULL;

    uint64_t prev_est_us = 0;
    for (uint32_t i = 0; i < 300; i++) {
        const uint64_t offboard_us = i * period_us;
        const uint64_t offset_us = (i >= 17) ? (base_offset_us + step_offset_us) : base_offset_us;
        const uint64_t local_us = offboard_us + offset_us;
        const uint64_t est_us = jc.correct_offboard_timestamp_usec(offboard_us, local_us);

        EXPECT_LE(est_us, local_us);
        if (i > 0) {
            const int64_t delta_us = int64_t(est_us) - int64_t(prev_est_us);
            EXPECT_LE(delta_us, 240000);
        }
        if (i >= 215 && i < 230) {
            // Within 15 samples (3s) of window 1 ending at sample 199,
            // lag must be well below the 50ms GPS health threshold.
            const int64_t lag_us = int64_t(local_us) - int64_t(est_us);
            EXPECT_LE(lag_us, 50000);
        }
        prev_est_us = est_us;
    }
}

AP_GTEST_MAIN()
