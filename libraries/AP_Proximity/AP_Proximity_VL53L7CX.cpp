// SPDX-License-Identifier: GPL-3.0-or-later
#include "AP_Proximity_VL53L7CX.h"
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL &hal;

// The DLN2 bridge limits each message to 256 bytes. Release the bus between
// chunks so other devices can run during the ST firmware upload.
static uint8_t transfer(VL53L7CX_Platform *platform, uint16_t reg, uint8_t *data, uint32_t len, bool read)
{
    auto *device = static_cast<AP_HAL::I2CDevice *>(platform->device);
    while (len > 0) {
        constexpr uint16_t chunk = 240;
        const uint16_t n = MIN(len, chunk);
        uint8_t tx[chunk+2];
        tx[0] = reg >> 8;
        tx[1] = reg & 0xff;
        if (!read) {
            memcpy(tx+2, data, n);
        }
        {
            WITH_SEMAPHORE(device->get_semaphore());
            if (!device->transfer(tx, read ? 2 : n+2, read ? data : nullptr, read ? n : 0)) {
                platform->failed = 1;
                return VL53L7CX_STATUS_ERROR;
            }
        }
        data += n;
        len -= n;
        reg += n;
    }
    return 0;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t n)
{
    return transfer(p, reg, data, n, true);
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t n)
{
    return transfer(p, reg, data, n, false);
}

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *data)
{
    return transfer(p, reg, data, 1, true);
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value)
{
    return transfer(p, reg, &value, 1, false);
}

void VL53L7CX_SwapBuffer(uint8_t *buf, uint16_t n)
{
    for (uint16_t i = 0; i+3 < n; i += 4) {
        uint32_t word;
        memcpy(&word, buf+i, 4);
        word = __builtin_bswap32(word);
        memcpy(buf+i, &word, 4);
    }
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p, uint32_t ms)
{
    hal.scheduler->delay(ms);
    return 0;
}

AP_Proximity_VL53L7CX::AP_Proximity_VL53L7CX(AP_Proximity &front, AP_Proximity::Proximity_State &s, AP_Proximity_Params &par) :
    AP_Proximity_Backend(front, s, par),
    dev(hal.i2c_mgr->get_device(AP_PROXIMITY_VL53L7CX_BUS, par.address.get() == 0 ? 0x29 : par.address.get()))
{
    if (!dev) {
        return;
    }
    dev->set_retries(2);
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_Proximity_VL53L7CX::worker, void),
                                      "VL53L7CX", 8192, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        hal.console->printf("VL53L7CX: worker creation failed\n");
    }
}

bool AP_Proximity_VL53L7CX::start_ranging()
{
    uint8_t alive = 0;
    // Discard the previous stream counter and ULD scratch state. ST init
    // performs a software reboot before loading firmware, including on retry.
    memset(&config, 0, sizeof(config));
    config.platform.device = dev.get();
    return vl53l7cx_is_alive(&config, &alive) == 0 && alive &&
           vl53l7cx_init(&config) == 0 &&
           vl53l7cx_set_resolution(&config, VL53L7CX_RESOLUTION_8X8) == 0 &&
           vl53l7cx_set_ranging_frequency_hz(&config, 10) == 0 &&
           vl53l7cx_start_ranging(&config) == 0 && !config.platform.failed;
}

// Only the worker accesses the ULD. Never wait for firmware, I2C or a frame
// in the vehicle scheduler. Retry on missing devices or stalled data.
void AP_Proximity_VL53L7CX::worker()
{
    while (true) {
        if (start_ranging()) {
            uint32_t last_ms = AP_HAL::millis();
            while (AP_HAL::millis() - last_ms < 1000) {
                hal.scheduler->delay(10);
                uint8_t ready = 0;
                if (vl53l7cx_check_data_ready(&config, &ready) != 0) {
                    break;
                }
                if (!ready) {
                    continue;
                }
                VL53L7CX_ResultsData data{};
                const uint8_t result = vl53l7cx_get_ranging_data(&config, &data);
                if (result == VL53L7CX_STATUS_CORRUPTED_FRAME && !config.platform.failed) {
                    continue; // Do not reload the firmware for one torn frame.
                }
                if (result != 0 || config.platform.failed) {
                    break;
                }
                Frame next{};
                bool targets = false;
                bool usable = false;
                for (uint8_t i = 0; i < 64; i++) {
                    if (!data.nb_target_detected[i]) {
                        continue;
                    }
                    targets = true;
                    if (data.target_status[i] == 5 && data.distance_mm[i] >= 20 && data.distance_mm[i] <= 3500) {
                        next.mm[i] = data.distance_mm[i];
                        usable = true;
                    }
                }
                last_ms = AP_HAL::millis();
                // Empty scenes are legitimate. Rejected returns alone do not
                // refresh health, but are not an I2C failure either.
                if (targets && !usable) {
                    continue;
                }
                next.timestamp_ms = last_ms;
                WITH_SEMAPHORE(_sem);
                pending = next;
            }
            if (!config.platform.failed) {
                vl53l7cx_stop_ranging(&config);
            }
        }
        hal.scheduler->delay(1000);
    }
}

void AP_Proximity_VL53L7CX::update()
{
    Frame frame;
    {
        WITH_SEMAPHORE(_sem);
        frame = pending;
    }
    if (frame.timestamp_ms == 0 || AP_HAL::millis() - frame.timestamp_ms > 500) {
        set_status(AP_Proximity::Status::NoData);
        return;
    }
    if (frame.timestamp_ms == processed_ms) {
        return;
    }
    processed_ms = frame.timestamp_ms;
    temp.reset();
    Vector3f pos;
    Matrix3f rotation;
    const bool push = database_prepare_for_push(pos, rotation);
    for (uint8_t i = 0; i < 64; i++) {
        if (frame.mm[i] == 0) {
            continue;
        }
        const float distance = frame.mm[i] / 1000.0f;
        // ST datasheet, Effective zone orientation: zone 0 sees the upper right.
        const float horizontal = (3.5f - (i % 8)) * 7.5f;
        const float vertical = (3.5f - (i / 8)) * 7.5f;
        const float yaw = correct_angle_for_orientation(horizontal);
        const float pitch = (params.orientation == 1 ? -1.0f : 1.0f) *
            degrees(atanf(tanf(radians(vertical)) * cosf(radians(horizontal))));
        if (ignore_reading(pitch, yaw, distance)) {
            continue;
        }
        temp.add_distance(frontend.boundary.get_face(pitch, yaw), pitch, yaw, distance);
        if (push) {
            database_push(yaw, pitch, distance, frame.timestamp_ms, pos, rotation);
        }
    }
    temp.update_3D_boundary(state.instance, frontend.boundary);
    set_status(AP_Proximity::Status::Good);
}
#endif
