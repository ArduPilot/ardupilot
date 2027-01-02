#pragma once

#include <stdint.h>

namespace EKF3 {

template <typename Matrix>
void copy_pos_vel_covariance(const Matrix &P, float cov[36])
{
    // The EKF state orders NED velocity before NED position.
    static constexpr uint8_t state_idx[6] = {7, 8, 9, 4, 5, 6};
    for (uint8_t i = 0; i < 6; i++) {
        for (uint8_t j = 0; j < 6; j++) {
            cov[i * 6 + j] = (float)P[state_idx[i]][state_idx[j]];
        }
    }
}

}
