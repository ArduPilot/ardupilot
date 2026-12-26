// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "AP_Proximity_Backend.h"
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
#include <AP_HAL/I2CDevice.h>
extern "C" {
#include "vl53l7cx/vl53l7cx_api.h"
}

class AP_Proximity_VL53L7CX : public AP_Proximity_Backend {
public:
    AP_Proximity_VL53L7CX(AP_Proximity &, AP_Proximity::Proximity_State &, AP_Proximity_Params &);
    void update() override;
    // Main-thread diagnostic for the bench example, not a transmission time.
    uint32_t last_frame_ms() const { return processed_ms; }
    float distance_min_m() const override { return 0.02f; }
    float distance_max_m() const override { return 3.5f; }

private:
    void worker();
    bool start_ranging();
    AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev;
    VL53L7CX_Configuration config{};
    AP_Proximity_Temp_Boundary temp;
    struct Frame {
        uint16_t mm[64];
        uint32_t timestamp_ms;
    } pending{};
    uint32_t processed_ms = 0;
};
#endif
