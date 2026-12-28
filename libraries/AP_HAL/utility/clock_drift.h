#pragma once

#include <stdint.h>

// Shared by the ChibiOS timer (C) and the SITL scheduler. The owner serialises
// changes with reads. A zeroed clock passes raw timestamps through unchanged.
struct clock_drift {
    uint64_t anchor_us;
    int64_t offset_us;
    uint32_t fraction;
    int32_t rate_q32;
};

// The observed error is raw ticks per reference second minus one million.
// Only divide when changing rate, outside the clock's critical section.
static inline int32_t clock_drift_rate(int32_t ppm)
{
    if (ppm < -10000 || ppm > 10000) {
        return 0;
    }
    return -(INT64_C(1) << 32) * ppm / (1000000 + ppm);
}

static inline uint64_t clock_drift_time(const struct clock_drift *clock, uint64_t raw_us)
{
    const uint64_t dt = raw_us - clock->anchor_us;
    // Split the product so a long holdover can span multiple 32-bit wraps.
    const int64_t low = (int64_t)(uint32_t)dt * clock->rate_q32 + clock->fraction;
    const int64_t high = (int64_t)(dt >> 32) * clock->rate_q32;
    return raw_us + clock->offset_us + high + (low >> 32);
}

static inline void clock_drift_set_rate(struct clock_drift *clock, uint64_t raw_us, int32_t rate_q32)
{
    // Anchor using the old rate, retaining fractional microseconds. Changing
    // the slope must never change the time returned for the current tick.
    clock->offset_us = (int64_t)(clock_drift_time(clock, raw_us) - raw_us);
    clock->fraction += (uint32_t)(raw_us - clock->anchor_us) * (uint32_t)clock->rate_q32;
    clock->anchor_us = raw_us;
    clock->rate_q32 = rate_q32;
}
