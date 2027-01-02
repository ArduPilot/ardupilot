#pragma once

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 *  shim AP_NavEKF3 into AP_AHRS_Backend
 */

#include "AP_AHRS_config.h"

#if AP_AHRS_NAVEKF3_ENABLED

#include <AP_NavEKF3/AP_NavEKF3.h>
#include "AP_AHRS_Backend.h"

class AP_AHRS_NavEKF3 : public AP_AHRS_Backend {
public:

    /* Do not allow copies */
    CLASS_NO_COPY(AP_AHRS_NavEKF3);
    AP_AHRS_NavEKF3() {}

    const char *shortname() const override { return "EKF3"; }

    void reset_gyro_drift() override { EKF3.resetGyroBias(); }

    void update() override;

    void get_results(Estimates &results) override;
    void reset() override {
        if (!started) {
            return;
        }
        started = EKF3.InitialiseFilter();
    }

    // EKF3 uses the magnitude of its own air-relative velocity, matching
    // its historical synthetic airspeed:
    bool synthetic_airspeed_EAS(const Estimates &results, float &airspeed_ret, AirspeedEstimateType &type) override WARN_IF_UNUSED;

    bool get_origin(Location &ret) const override WARN_IF_UNUSED {
        return EKF3.getOriginLLH(ret);
    }
    bool set_origin(const Location &loc) override {
        return EKF3.setOriginLLH(loc);
    }

    bool            use_compass() override WARN_IF_UNUSED {
        return EKF3.use_compass();
    }

#if AP_COMPASS_LEARN_COPY_FROM_EKF_ENABLED
    bool get_mag_offsets(uint8_t mag_idx, Vector3f &magOffsets) const override WARN_IF_UNUSED {
        return EKF3.getMagOffsets(mag_idx, magOffsets);
    }
#endif  // AP_COMPASS_LEARN_COPY_FROM_EKF_ENABLED

    void resetHeightDatum(void) override {
        EKF3.resetHeightDatum();
    }
    void request_yaw_reset() override {
        EKF3.requestYawReset();
    }
    void check_lane_switch() override {
        EKF3.checkLaneSwitch();
    }

    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const override WARN_IF_UNUSED;

    // return the innovations for the specified instance
    // An out of range instance (eg -1) returns data for the primary instance
    bool get_innovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const override WARN_IF_UNUSED {
        return EKF3.getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
    }

    // this is out here so parameters can be poked into it
    static NavEKF3 EKF3;

    bool start() WARN_IF_UNUSED;
    bool started;
    uint32_t start_time_ms;  // timer used to delay starting the filter

    // a counter which is incremented each time the primary core changes:
    AP_AHRS_ResetCounter<int8_t> attitude_reset_tracker;

    AP_AHRS_ResetCounter<uint16_t> yaw_reset_tracker;
    AP_AHRS_ResetCounter<uint16_t> position_NE_reset_tracker;
    AP_AHRS_ResetCounter<uint16_t> position_D_reset_tracker;
};

#endif  // AP_AHRS_NAVEKF3_ENABLED
