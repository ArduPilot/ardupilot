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
  Address assignment for an array of VL53L0X/VL53L1X sensors with a
  PCA9554 IO expander driving their XSHUT lines.

  Based on ArduPilot PR #10739 by Dmitri Ranfft.
 */

#include "AP_RangeFinder_9xVL53LXX.h"

#if AP_RANGEFINDER_9XVL53LXX_ENABLED

#include <stdio.h>

extern const AP_HAL::HAL &hal;

static constexpr uint8_t MUX_ADDR = 0x20;
static constexpr uint8_t SENSOR_DEFAULT_ADDR = 0x29;
static constexpr uint8_t SENSOR_TEMP_ADDR = 0x2A;

// PCA9554 registers
static constexpr uint8_t MUX_OUTPUT_PORT_REG = 0x01;
static constexpr uint8_t MUX_CONFIG_REG = 0x03;

// VL53L0X / VL53L1X registers used here
static constexpr uint8_t VL53L0X_MODEL_ID_REG = 0xC0;   // 0xEE 0xAA
static constexpr uint8_t VL53L0X_ADDRESS_REG = 0x8A;
static constexpr uint16_t VL53L1X_MODEL_ID_REG = 0x010F; // 0xEA 0xCC
static constexpr uint16_t VL53L1X_ADDRESS_REG = 0x0001;
static constexpr uint16_t VL53L1X_FIRMWARE_STATUS_REG = 0x00E5;

static constexpr uint8_t BOOT_TIMEOUT_MS = 10; // tBOOT is 1.2 ms in both datasheets
static constexpr uint8_t ATTEMPTS = 5;

// bitmask of buses whose expander outputs were reset in this boot
static uint32_t buses_reset;

bool AP_RangeFinder_9xVL53LXX::write_mux(AP_HAL::I2CDevice &mux, uint8_t reg, uint8_t value)
{
    mux.set_address(MUX_ADDR);
    for (uint8_t i = 0; i < ATTEMPTS; i++) {
        uint8_t v;
        if (mux.write_register(reg, value) &&
            mux.read_registers(reg, &v, 1) &&
            v == value) {
            return true;
        }
        hal.scheduler->delay(1);
    }
    return false;
}

bool AP_RangeFinder_9xVL53LXX::expander_present(AP_HAL::I2CDevice &mux)
{
    uint8_t v;
    mux.set_address(MUX_ADDR);
    return mux.read_registers(MUX_CONFIG_REG, &v, 1);
}

/*
  identify the sensor at addr. The VL53L0X check comes first: it is an
  8 bit register read, while the VL53L1X check writes a 2 byte index,
  which a VL53L0X would take as a register write.
 */
AP_RangeFinder_9xVL53LXX::Model AP_RangeFinder_9xVL53LXX::identify(AP_HAL::I2CDevice &dev, uint8_t addr)
{
    dev.set_address(addr);
    uint8_t id[2];
    if (!dev.read_registers(VL53L0X_MODEL_ID_REG, id, 2)) {
        return Model::None;
    }
    if (id[0] == 0xEE && id[1] == 0xAA) {
        return Model::VL53L0X;
    }
    const uint8_t reg[2] = { uint8_t(VL53L1X_MODEL_ID_REG >> 8), uint8_t(VL53L1X_MODEL_ID_REG & 0xFF) };
    if (dev.transfer(reg, 2, id, 2) && id[0] == 0xEA && id[1] == 0xCC) {
        return Model::VL53L1X;
    }
    return Model::None;
}

// move the sensor at "from" to "to" and check it answers there
bool AP_RangeFinder_9xVL53LXX::move(AP_HAL::I2CDevice &dev, uint8_t from, uint8_t to, Model model)
{
    for (uint8_t i = 0; i < ATTEMPTS; i++) {
        dev.set_address(from);
        if (model == Model::VL53L0X) {
            dev.write_register(VL53L0X_ADDRESS_REG, to);
        } else {
            const uint8_t b[3] = { uint8_t(VL53L1X_ADDRESS_REG >> 8), uint8_t(VL53L1X_ADDRESS_REG & 0xFF), to };
            dev.transfer(b, 3, nullptr, 0);
        }
        if (identify(dev, to) == model) {
            return true;
        }
        hal.scheduler->delay(1);
    }
    return false;
}

// wait until a sensor that was just enabled answers on the default address
bool AP_RangeFinder_9xVL53LXX::wait_for_boot(AP_HAL::I2CDevice &dev, Model &model)
{
    for (uint8_t ms = 0; ms < BOOT_TIMEOUT_MS; ms++) {
        hal.scheduler->delay(1);
        model = identify(dev, SENSOR_DEFAULT_ADDR);
        if (model == Model::VL53L0X) {
            return true;
        }
        if (model == Model::VL53L1X) {
            const uint8_t reg[2] = { uint8_t(VL53L1X_FIRMWARE_STATUS_REG >> 8), uint8_t(VL53L1X_FIRMWARE_STATUS_REG & 0xFF) };
            uint8_t status;
            if (dev.transfer(reg, 2, &status, 1) && (status & 0x01)) {
                return true;
            }
        }
    }
    return false;
}

bool AP_RangeFinder_9xVL53LXX::assign_address(uint8_t bus, uint8_t addr, int8_t pin, int8_t orientation)
{
    if (addr == MUX_ADDR || addr == SENSOR_TEMP_ADDR || addr == 0 || addr > 0x7F) {
        printf("9xVL53LXX: address 0x%02x is reserved\n", unsigned(addr));
        return false;
    }

    // without a valid pin, derive it from the orientation, assuming the
    // default layout (always-on sensor facing down, pin 7 forward)
    if (pin < 0 || pin > 7) {
        if (orientation >= 0 && orientation <= 7) {
            pin = (orientation + 7) % 8;
        } else if (orientation == 24 || orientation == 25) {
            pin = -1;
        } else {
            printf("9xVL53LXX: PIN and ORIENT do not select a sensor\n");
            return false;
        }
    }

    AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev = hal.i2c_mgr->get_device(bus, MUX_ADDR);
    if (!dev) {
        return false;
    }
    WITH_SEMAPHORE(dev->get_semaphore());
    if (!expander_present(*dev)) {
        return false;
    }
    return assign_locked(*dev, bus, addr, pin);
}

bool AP_RangeFinder_9xVL53LXX::assign_locked(AP_HAL::I2CDevice &dev, uint8_t bus, uint8_t addr, int8_t pin)
{
    // first use on this bus: drive every XSHUT low. This puts the
    // switchable sensors in reset, so they all start at the default
    // address, also after a restart without a power cycle
    if (!(buses_reset & (1U << bus))) {
        if (!write_mux(dev, MUX_OUTPUT_PORT_REG, 0x00) ||
            !write_mux(dev, MUX_CONFIG_REG, 0x00)) {
            printf("9xVL53LXX: bus %u: cannot configure the IO expander\n", unsigned(bus));
            return false;
        }
        buses_reset |= 1U << bus;
        hal.scheduler->delay(1);
    }

    if (pin < 0) {
        // the always-on sensor: at addr already (configured earlier),
        // at the default address after power up, or at the temporary
        // address if a previous assignment was interrupted
        if (identify(dev, addr) != Model::None) {
            return true;
        }
        Model m = identify(dev, SENSOR_DEFAULT_ADDR);
        if (m != Model::None) {
            return move(dev, SENSOR_DEFAULT_ADDR, addr, m);
        }
        m = identify(dev, SENSOR_TEMP_ADDR);
        if (m != Model::None) {
            return move(dev, SENSOR_TEMP_ADDR, addr, m);
        }
        printf("9xVL53LXX: bus %u: always-on sensor not found\n", unsigned(bus));
        return false;
    }

    const uint8_t pin_mask = 1U << pin;
    uint8_t out;
    dev.set_address(MUX_ADDR);
    if (!dev.read_registers(MUX_OUTPUT_PORT_REG, &out, 1)) {
        return false;
    }
    if (out & pin_mask) {
        // already enabled in this boot, e.g. the pin is listed twice
        return identify(dev, addr) != Model::None;
    }
    if (addr != SENSOR_DEFAULT_ADDR && identify(dev, addr) != Model::None) {
        printf("9xVL53LXX: address 0x%02x is already in use\n", unsigned(addr));
        return false;
    }

    // park the sensor occupying the default address
    const Model parked = identify(dev, SENSOR_DEFAULT_ADDR);
    if (parked != Model::None) {
        if (addr == SENSOR_DEFAULT_ADDR ||
            identify(dev, SENSOR_TEMP_ADDR) != Model::None ||
            !move(dev, SENSOR_DEFAULT_ADDR, SENSOR_TEMP_ADDR, parked)) {
            printf("9xVL53LXX: cannot free address 0x%02x\n", unsigned(SENSOR_DEFAULT_ADDR));
            return false;
        }
    }

    bool ret = false;
    Model m = Model::None;
    if (!write_mux(dev, MUX_OUTPUT_PORT_REG, out | pin_mask)) {
        printf("9xVL53LXX: cannot enable pin %d\n", int(pin));
    } else if (!wait_for_boot(dev, m)) {
        printf("9xVL53LXX: no sensor on pin %d\n", int(pin));
        write_mux(dev, MUX_OUTPUT_PORT_REG, out);
    } else if (addr == SENSOR_DEFAULT_ADDR) {
        ret = true;
    } else {
        ret = move(dev, SENSOR_DEFAULT_ADDR, addr, m);
        if (!ret) {
            printf("9xVL53LXX: cannot move pin %d sensor to 0x%02x\n", int(pin), unsigned(addr));
        }
    }

    if (parked != Model::None && !move(dev, SENSOR_TEMP_ADDR, SENSOR_DEFAULT_ADDR, parked)) {
        printf("9xVL53LXX: cannot move sensor back to 0x%02x\n", unsigned(SENSOR_DEFAULT_ADDR));
        ret = false;
    }
    return ret;
}

#endif  // AP_RANGEFINDER_9XVL53LXX_ENABLED
