#pragma once

#include <stdint.h>

namespace GlobalPositionIntCov {

inline void use_altitude_up(float cov[36])
{
    // Convert position D to altitude up, but preserve velocity D.
    for (uint8_t i = 0; i < 6; i++) {
        if (i != 2) {
            cov[2 * 6 + i] = -cov[2 * 6 + i];
            cov[i * 6 + 2] = -cov[i * 6 + 2];
        }
    }
}

// Replace the position block with GPS accuracy (m), keeping the velocity block.
inline void use_gps_position_accuracy(float cov[36], float hacc, float vacc)
{
    for (uint8_t i = 0; i < 3; i++) {
        for (uint8_t j = 0; j < 6; j++) {
            cov[i * 6 + j] = 0;
            cov[j * 6 + i] = 0;
        }
    }
    // hacc is a 2D RMS, so split it equally between N and E
    cov[0 * 6 + 0] = 0.5f * hacc * hacc;
    cov[1 * 6 + 1] = 0.5f * hacc * hacc;
    cov[2 * 6 + 2] = vacc * vacc;
}

}
