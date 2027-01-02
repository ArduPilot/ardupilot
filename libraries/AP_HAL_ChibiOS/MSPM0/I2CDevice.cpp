// SPDX-License-Identifier: GPL-3.0-or-later

#include "Board.h"
#include "I2CDevice.h"
#include <AP_HAL/AP_HAL.h>
#include <algorithm>

#include "native.h"

static I2CConfig compass_config;

void MSPM0::I2CBus::init()
{
    configure(400000);
}

void MSPM0::I2CBus::configure(uint32_t speed_hz)
{
    compass_config.speed_hz = speed_hz;
    i2cStart(&I2CD2, &compass_config);
    clock_hz = speed_hz;
}

bool MSPM0::I2CBus::transfer(uint8_t address, const uint8_t *src, uint32_t src_len,
                            uint8_t *dst, uint32_t dst_len, bool split, uint32_t timeout_us)
{
    if (!src_len && !dst_len) {
        return true;
    }
    compass_config.timeout_us = timeout_us;
    compass_config.split = split;
    const sysinterval_t timeout = TIME_US2I(timeout_us);
    const msg_t result = src_len ?
        i2cMasterTransmitTimeout(&I2CD2, address, src, src_len, dst, dst_len, timeout) :
        i2cMasterReceiveTimeout(&I2CD2, address, dst, dst_len, timeout);
    return result == MSG_OK;
}

AP_HAL::I2CDevice *MSPM0::I2CBus::get_device_ptr(uint8_t bus, uint8_t address, uint32_t speed,
                                                bool smbus, uint32_t timeout_ms)
{
    if (bus != 0 || address > 0x7F || smbus) {
        return nullptr;
    }
    return NEW_NOTHROW MSPM0::I2CDevice(*this, address, speed, timeout_ms);
}

void MSPM0::I2CBus::service()
{
    const uint32_t now = AP_HAL::micros();
    for (auto &callback : callbacks) {
        if (callback.owner != nullptr && int32_t(now - callback.due) >= 0) {
            callback.due = now + callback.period;
            WITH_SEMAPHORE(semaphore);
            callback_start = AP_HAL::micros();
            failed = false;
            servicing = true;
            callback.proc();
            servicing = false;
            if (failed) {
                callback.due = AP_HAL::micros() + std::max<uint32_t>(callback.period, 100000U);
                return;
            }
        }
    }
}

MSPM0::I2CDevice::I2CDevice(I2CBus &parent, uint8_t address, uint32_t speed, uint32_t timeout_ms) :
    bus(parent),
    high_speed_hz(speed >= 400000 ? 400000 : 100000),
    speed_hz(high_speed_hz),
    timeout_us(std::max<uint32_t>(1U, std::min<uint32_t>(timeout_ms, 100U)) * 1000U)
{
    _bus_id.devid_s.bus = 0;
    set_address(address);
}

MSPM0::I2CDevice::~I2CDevice()
{
    for (auto &callback : bus.callbacks) {
        if (callback.owner == this) {
            callback.owner = nullptr;
        }
    }
}

bool MSPM0::I2CDevice::set_speed(Speed speed)
{
    speed_hz = speed == SPEED_LOW ? 100000 : high_speed_hz;
    return true;
}

bool MSPM0::I2CDevice::transfer(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_len)
{
    if (src_len > 4095U || dst_len > 4095U || (!src && src_len) || (!dst && dst_len)) {
        return false;
    }
    WITH_SEMAPHORE(bus.semaphore);
    if (speed_hz != bus.clock_hz) {
        bus.configure(speed_hz);
    }
    // Keep probe retries. Share one deadline across all transfers of a periodic sample.
    uint32_t timeout = timeout_us;
    if (bus.servicing) {
        const uint32_t budget = speed_hz >= 400000U ? 1000U : 2500U;
        const uint32_t elapsed = AP_HAL::micros() - bus.callback_start;
        if (bus.failed || elapsed >= budget) {
            bus.failed = true;
            return false;
        }
        timeout = std::min(timeout, budget - elapsed);
    }
    for (uint16_t attempt = 0; attempt <= (bus.servicing ? 0 : retries); ++attempt) {
        if (bus.transfer(get_bus_address(), src, src_len, dst, dst_len, split, timeout)) {
            return true;
        }
        bus.configure(speed_hz);
    }
    bus.failed = bus.servicing;
    return false;
}

bool MSPM0::I2CDevice::read_registers_multiple(uint8_t start, uint8_t *dst,
                                              uint32_t length, uint8_t times)
{
    for (uint8_t i = 0; i < times; ++i) {
        if (!read_registers(start, dst + i * length, length)) {
            return false;
        }
    }
    return true;
}

AP_HAL::Device::PeriodicHandle MSPM0::I2CDevice::register_periodic_callback(uint32_t period,
                                                                           PeriodicCb proc)
{
    if (period == 0 || period > INT32_MAX || !proc) {
        return nullptr;
    }
    for (auto &callback : bus.callbacks) {
        if (callback.owner == nullptr) {
            callback = {this, proc, period, AP_HAL::micros() + period};
            return &callback;
        }
    }
    return nullptr;
}

bool MSPM0::I2CDevice::adjust_periodic_callback(PeriodicHandle handle, uint32_t period)
{
    for (auto &callback : bus.callbacks) {
        if (handle == &callback && callback.owner == this && period != 0 && period <= INT32_MAX) {
            callback.period = period;
            callback.due = AP_HAL::micros() + period;
            return true;
        }
    }
    return false;
}
