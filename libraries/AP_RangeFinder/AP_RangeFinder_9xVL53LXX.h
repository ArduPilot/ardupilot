#pragma once

#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_9XVL53LXX_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>

/*
  I2C address assignment for an array of VL53L0X/VL53L1X sensors whose
  XSHUT lines are driven by a PCA9554 IO expander at 0x20, e.g. the
  9xVL53LXX board (https://github.com/ipmgroup/RangeFinder_9xVL53LXX_hardware).
  One sensor has no XSHUT line and is always on (PIN -1); the others
  start at the default address 0x29 and get their own address one by one.
 */
class AP_RangeFinder_9xVL53LXX {
public:
    // move the sensor on expander pin "pin" (-1: the always-on sensor)
    // to "addr" on I2C bus "bus". Returns false if there is no expander
    // on the bus or the sensor could not be moved.
    static bool assign_address(uint8_t bus, uint8_t addr, int8_t pin, int8_t orientation);

private:
    enum class Model : uint8_t { None, VL53L0X, VL53L1X };

    static bool assign_locked(AP_HAL::I2CDevice &dev, uint8_t bus, uint8_t addr, int8_t pin);
    static bool expander_present(AP_HAL::I2CDevice &mux);
    static Model identify(AP_HAL::I2CDevice &dev, uint8_t addr);
    static bool move(AP_HAL::I2CDevice &dev, uint8_t from, uint8_t to, Model model);
    static bool wait_for_boot(AP_HAL::I2CDevice &dev, Model &model);
    static bool write_mux(AP_HAL::I2CDevice &mux, uint8_t reg, uint8_t value);
};

#endif  // AP_RANGEFINDER_9XVL53LXX_ENABLED
