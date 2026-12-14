/*
 * Copyright (C) 2026 Benewake (Beijing) Co., Ltd.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "AP_RangeFinder_Benewake_TFNova.h"

#if AP_RANGEFINDER_BENEWAKE_TFNOVA_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <GCS_MAVLink/GCS.h>

static constexpr uint8_t DIST_LOW_REG = 0x00;
static constexpr uint8_t VERSION_REVISION_REG = 0x0A;
static constexpr uint16_t INVALID_DISTANCE = 0xFFFF;
static constexpr uint32_t SAMPLE_PERIOD_US = 50000;
static constexpr uint32_t STALE_TIMEOUT_MS = 200;

bool AP_RangeFinder_Benewake_TFNova::init()
{
    {
        WITH_SEMAPHORE(dev.get_semaphore());
        dev.set_retries(3);

        // TF-Nova version order is revision, minor, major at 0x0A..0x0C.
        uint8_t version[3]{};
        if (!dev.read_registers(VERSION_REVISION_REG, version, sizeof(version)) ||
            version[2] == 0 || version[2] == 0xFF) {
            return false;
        }

        // Version is a presence check; it does not uniquely identify the model.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "TF-Nova: firmware %u.%u.%u",
                      version[2], version[1], version[0]);
    }

    dev.register_periodic_callback(SAMPLE_PERIOD_US,
                                   FUNCTOR_BIND_MEMBER(&AP_RangeFinder_Benewake_TFNova::timer, void));
    return true;
}

void AP_RangeFinder_Benewake_TFNova::timer()
{
    // TF-Nova I2C distance is a little-endian centimetre value at 0x00..0x01.
    // The datasheet permits a repeated-start read used by read_registers().
    uint8_t raw[2];
    if (!dev.read_registers(DIST_LOW_REG, raw, sizeof(raw))) {
        return;
    }

    const uint16_t distance_cm = (uint16_t(raw[1]) << 8) | raw[0];
    if (distance_cm == 0 || distance_cm == INVALID_DISTANCE) {
        return;
    }

    // No TFS20-L peak threshold is applied: TF-Nova validity semantics differ.
    WITH_SEMAPHORE(_sem);
    distance_sum_cm += distance_cm;
    sample_count++;
}

void AP_RangeFinder_Benewake_TFNova::update()
{
    WITH_SEMAPHORE(_sem);
    if (sample_count > 0) {
        state.distance_m = 0.01f * distance_sum_cm / sample_count;
        state.last_reading_ms = AP_HAL::millis();
        update_status(); // Use configured RNGFND min/max, not TFS20-L limits.
        distance_sum_cm = 0;
        sample_count = 0;
    } else if (AP_HAL::millis() - state.last_reading_ms > STALE_TIMEOUT_MS) {
        set_status(RangeFinder::Status::NoData);
    }
}

#endif // AP_RANGEFINDER_BENEWAKE_TFNOVA_ENABLED
