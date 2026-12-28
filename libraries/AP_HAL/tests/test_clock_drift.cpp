#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/clock_drift.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

TEST(ClockDrift, ReciprocalAndHoldover)
{
    for (int32_t ppm : {-10000, -6631, 0, 1, 2500, 10000}) {
        clock_drift clock {};
        constexpr uint64_t start = UINT32_MAX - 1234U;
        EXPECT_EQ(clock_drift_time(&clock, start), start);
        clock_drift_set_rate(&clock, start, clock_drift_rate(ppm));
        const uint64_t elapsed = 10000ULL * (1000000 + ppm);
        const int64_t error = clock_drift_time(&clock, start + elapsed) - start - 10000000000ULL;
        EXPECT_LE(llabs(error), 3);
    }
}

TEST(ClockDrift, Continuous)
{
    clock_drift clock {};
    clock_drift reference {};
    clock_drift_set_rate(&reference, 0, clock_drift_rate(2500));
    for (uint64_t t = 0; t < 5000; t++) {
        const uint64_t before = clock_drift_time(&clock, t);
        clock_drift_set_rate(&clock, t, clock_drift_rate(2500));
        EXPECT_EQ(before, clock_drift_time(&clock, t));
        EXPECT_EQ(before, clock_drift_time(&reference, t));
        EXPECT_GE(clock_drift_time(&clock, t+1), before);
    }
    const uint64_t before = clock_drift_time(&clock, 5000);
    clock_drift_set_rate(&clock, 5000, clock_drift_rate(-6631));
    EXPECT_EQ(clock_drift_time(&clock, 5000), before);
    EXPECT_GT(clock_drift_time(&clock, 6000), before + 1000);
}

TEST(ClockDrift, RawDelay)
{
    EXPECT_EQ(clock_drift_raw_delay(0, 10000), 0U);
    EXPECT_EQ(clock_drift_raw_delay(1, -10000), 1U);
    EXPECT_EQ(clock_drift_raw_delay(2500, 0), 2500U);
    EXPECT_EQ(clock_drift_raw_delay(1000, 2500), 1003U);
    EXPECT_EQ(clock_drift_raw_delay(1000, -2500), 997U);
    EXPECT_EQ(clock_drift_raw_delay(60000, -6631), 59602U);
    EXPECT_EQ(clock_drift_raw_delay(UINT16_MAX, 10000), 66190U);
}

AP_GTEST_MAIN()
