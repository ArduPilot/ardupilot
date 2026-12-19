#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_HAL/Semaphores.h>
#include <driver/gpio.h>

extern const AP_HAL::HAL& hal;

void stampfly_board_init(void)
{
    // Set interrupts as input
    hal.gpio->pinMode(HAL_RANGEFINDER_VL53L3CX_INT_DOWN, HAL_GPIO_INPUT);
    hal.gpio->pinMode(HAL_RANGEFINDER_VL53L3CX_INT_FORWARD, HAL_GPIO_INPUT);

    // Hold both VL53L3CX sensors in reset
    hal.gpio->pinMode(VL53L3CX_XSHUT_DOWN, 1);
    hal.gpio->pinMode(VL53L3CX_XSHUT_FORWARD, 1);

    hal.gpio->write(VL53L3CX_XSHUT_DOWN, 0);
    hal.gpio->write(VL53L3CX_XSHUT_FORWARD, 0);

    hal.scheduler->delay(10);

    // Start the downward-facing sensor at its default address (0x29)
    hal.gpio->write(VL53L3CX_XSHUT_DOWN, 1);
    hal.scheduler->delay(10);

    // Obtain an I2C handle for the sensor on internal bus 0
    auto dev = hal.i2c_mgr->get_device(0, 0x29);
    if (!dev) {
        hal.console->printf("VL53L3CX: Failed to get I2C device\n");
        return;
    }

    // Change the downward sensor address from 0x29 to 0x30
    const uint8_t address_cmd[] = {0x00, 0x01, 0x30};

    bool success;
    {
        WITH_SEMAPHORE(*dev->get_semaphore());
        success = dev->transfer(address_cmd, sizeof(address_cmd), nullptr, 0);
    }

    if (!success) {
        hal.console->printf("VL53L3CX: Failed to change downward sensor address\n");
        return;
    }

    // Start the forward-facing sensor; it retains address 0x29
    hal.gpio->write(VL53L3CX_XSHUT_FORWARD, 1);
    hal.scheduler->delay(10);
}
