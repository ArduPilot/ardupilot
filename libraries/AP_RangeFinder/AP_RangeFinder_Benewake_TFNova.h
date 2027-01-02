/*
 * Copyright (C) 2026 Benewake (Beijing) Co., Ltd.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_BENEWAKE_TFNOVA_ENABLED

#include "AP_RangeFinder.h"
#include "AP_RangeFinder_Backend_I2C.h"

class AP_RangeFinder_Benewake_TFNova : public AP_RangeFinder_Backend_I2C
{
public:
    static AP_RangeFinder_Backend *detect(RangeFinder::RangeFinder_State &_state,
                                          AP_RangeFinder_Params &_params,
                                          AP_HAL::I2CDevice &dev) {
        return configure(NEW_NOTHROW AP_RangeFinder_Benewake_TFNova(_state, _params, dev));
    }

    void update() override;

protected:
    MAV_DISTANCE_SENSOR _get_mav_distance_sensor_type() const override {
        return MAV_DISTANCE_SENSOR_LASER;
    }

private:
    using AP_RangeFinder_Backend_I2C::AP_RangeFinder_Backend_I2C;

    bool init() override;
    void timer();

    uint32_t distance_sum_cm = 0;
    uint16_t sample_count = 0;
};

#endif // AP_RANGEFINDER_BENEWAKE_TFNOVA_ENABLED
