// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/I2CDevice.h>
#include "Semaphores.h"

namespace MSPM0 {

class I2CDevice;

class I2CBus : public AP_HAL::I2CDeviceManager {
public:
    void init();
    void service();

    AP_HAL::I2CDevice *get_device_ptr(uint8_t bus, uint8_t address, uint32_t bus_clock,
                                      bool use_smbus, uint32_t timeout_ms) override;
    uint32_t get_bus_mask() const override { return 1; }
    uint32_t get_bus_mask_external() const override { return 1; }
    uint32_t get_bus_mask_internal() const override { return 0; }

private:
    friend class I2CDevice;

    struct Callback {
        I2CDevice *owner;
        AP_HAL::Device::PeriodicCb proc;
        uint32_t period;
        uint32_t due;
    };

    void configure(uint32_t speed_hz);
    bool transfer(uint8_t address, const uint8_t *src, uint32_t src_len,
                  uint8_t *dst, uint32_t dst_len, bool split, uint32_t timeout_us);
    Semaphore semaphore;
    Callback callbacks[3];
    bool servicing = false;
    bool failed = false;
    uint32_t callback_start = 0;
    uint32_t clock_hz;
};

class I2CDevice : public AP_HAL::I2CDevice {
public:
    I2CDevice(I2CBus &bus, uint8_t address, uint32_t speed_hz, uint32_t timeout_ms);
    ~I2CDevice() override;
    bool set_speed(Speed speed) override;
    void set_address(uint8_t address) override { _bus_id.devid_s.address = address; }
    void set_retries(uint8_t attempts) override { retries = attempts; }
    void set_split_transfers(bool enable) override { split = enable; }
    bool transfer(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_len) override;
    bool read_registers_multiple(uint8_t start, uint8_t *dst, uint32_t length, uint8_t times) override;
    AP_HAL::Semaphore *get_semaphore() override { return &bus.semaphore; }
    PeriodicHandle register_periodic_callback(uint32_t period, PeriodicCb proc) override;
    bool adjust_periodic_callback(PeriodicHandle handle, uint32_t period) override;

private:
    I2CBus &bus;
    const uint32_t high_speed_hz;
    uint32_t speed_hz;
    const uint32_t timeout_us;
    uint8_t retries = 0;
    bool split = false;
};

}
