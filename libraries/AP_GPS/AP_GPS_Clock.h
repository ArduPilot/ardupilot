#pragma once

#include <AP_Math/AP_Math.h>
#include <string.h>

// Estimate oscillator error from GNSS time of week and local raw arrival time.
// Only differences are used, so constant receiver and transport delays cancel.
class AP_GPS_Clock {
public:
    void init(int32_t boot_ppm)
    {
        applied_ppm = boot_ppm;
        count = 0;
        stable = false;
    }

    bool stable_estimate(int32_t &ppm) const
    {
        if (!stable) {
            return false;
        }
        ppm = applied_ppm;
        return true;
    }

    uint32_t raw_age_us(uint32_t age_us) const
    {
        return age_us + int64_t(age_us) * applied_ppm / 1000000;
    }

    bool update(uint32_t tow_ms, uint32_t raw_us, int32_t &ppm)
    {
        stable = false;
        const Sample sample {tow_ms, raw_us};
        if (count != 0) {
            if (tow_ms == last.tow_ms) {
                return false;
            }
            // Start a fresh history after a gap, week rollover or clock jump.
            // The HAL holds the last accepted rate during reacquisition.
            if (tow_ms - last.tow_ms > 2000 || raw_us - last.raw_us > 2200000 ||
                sample.error_us(last) > 50000 || sample.error_us(last) < -50000) {
                count = 0;
            }
        }
        last = sample;

        // Keep the least delayed observation in each five second window.
        // Use its actual epoch when calculating slopes, not the bin centre.
        if (count != 0 && tow_ms / 5000 == history[count-1].tow_ms / 5000) {
            Sample &best = history[count-1];
            // Remove the known skew before comparing transport delays.
            if (raw_us - best.raw_us < raw_age_us((tow_ms - best.tow_ms) * 1000U)) {
                best = sample;
            }
            return false;
        }

        // Use three disjoint pairs of completed windows. Require agreement
        // before applying a new rate, then extend the baseline to about 2 min.
        bool change = false;
        if (count >= 8) {
            int32_t estimates[3];
            for (uint8_t i = 0; i < 3; i++) {
                const Sample &a = history[i];
                const Sample &b = history[count-3+i];
                estimates[i] = int64_t(b.error_us(a)) * 1000 / (b.tow_ms - a.tow_ms);
            }
            const int32_t low = MIN(estimates[0], MIN(estimates[1], estimates[2]));
            const int32_t high = MAX(estimates[0], MAX(estimates[1], estimates[2]));
            const int32_t median = estimates[0] + estimates[1] + estimates[2] - low - high;
            if (high - low <= 300 && median >= -10000 && median <= 10000) {
                // Avoid disciplining a good clock to arrival jitter.
                const int32_t deadband = applied_ppm == 0 ? 100 : 50;
                const int32_t target = abs(median) < deadband ? 0 : median;
                if (abs(target - applied_ppm) >= 10) {
                    applied_ppm = target;
                    ppm = target;
                    change = true;
                }
                // Persistence requires a fresh, tighter fit over the full
                // history, even if the live rate has already converged.
                stable = count == ARRAY_SIZE(history) && high - low <= 100;
            }
        }
        if (count == ARRAY_SIZE(history)) {
            memmove(history, history+1, sizeof(history)-sizeof(Sample));
            count--;
        }
        history[count++] = sample;
        return change;
    }

private:
    struct Sample {
        uint32_t tow_ms;
        uint32_t raw_us;
        int32_t error_us(const Sample &older) const {
            // Unsigned subtraction handles the raw microsecond wrap.
            return int32_t(raw_us - older.raw_us - (tow_ms - older.tow_ms)*1000U);
        }
    };
    Sample last;
    Sample history[24];
    uint8_t count;
    bool stable;
    int32_t applied_ppm;
};
