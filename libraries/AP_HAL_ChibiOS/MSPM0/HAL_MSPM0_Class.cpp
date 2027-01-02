// SPDX-License-Identifier: GPL-3.0-or-later

#include "AP_HAL_MSPM0.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_MSPM0

#include "Board.h"
#include "CANIface.h"
#include "GPIO.h"
#include "I2CDevice.h"
#include "Scheduler.h"
#include "UARTDriver.h"
#include "Storage.h"
#include "Util.h"

#include <AP_HAL_Empty/AnalogIn.h>
#include <AP_HAL_Empty/Flash.h>
#include <AP_HAL_Empty/RCInput.h>
#include <AP_HAL_Empty/RCOutput.h>
#include <AP_HAL_Empty/SPIDevice.h>
#include <AP_HAL_Empty/UARTDriver.h>
#include <AP_HAL_Empty/WSPIDevice.h>

namespace {

Empty::UARTDriver console;
MSPM0::UARTDriver gps_uart;
MSPM0::I2CBus i2c;
Empty::SPIDeviceManager spi;
Empty::WSPIDeviceManager wspi;
Empty::AnalogIn analog;
MSPM0::Storage storage;
MSPM0::GPIO gpio;
Empty::RCInput rcin;
Empty::RCOutput rcout;
MSPM0::Scheduler scheduler_driver;
MSPM0::Util util_driver;
Empty::Flash flash;
MSPM0::CANIface can0;
AP_HAL::CANIface *can_ifaces[HAL_NUM_CAN_IFACES] = {&can0};

}

HAL_MSPM0::HAL_MSPM0() :
    AP_HAL::HAL(&::console, nullptr, nullptr, &gps_uart, nullptr,
                nullptr, nullptr, nullptr, nullptr, nullptr,
                &::i2c, &::spi, &::wspi, &analog, &::storage, &::console,
                &::gpio, &::rcin, &::rcout, &scheduler_driver, &util_driver,
                nullptr, &::flash, can_ifaces)
{
}

void HAL_MSPM0::run(int argc, char * const argv[], Callbacks *callbacks) const
{
    MSPM0::board_init();
    gpio->init();
    // Storage and I2C start in thread context after chSysInit().
    scheduler_driver.register_io_process(FUNCTOR_BIND(&i2c, &MSPM0::I2CBus::service, void));
    scheduler_driver.start(*callbacks);
}

const AP_HAL::HAL& AP_HAL::get_HAL()
{
    return AP_HAL::get_HAL_mutable();
}

AP_HAL::HAL& AP_HAL::get_HAL_mutable()
{
    static HAL_MSPM0 hal;
    return hal;
}

#endif
