/*
   IS31FL3193 I2C driver

   Copyright (C) 2026 Pixon Technologies Corporation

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

   Datasheet: https://www.lumissil.com/assets/pdf/core/IS31FL3193_DS.pdf

 */
#pragma once

#include "AP_Notify_config.h"

#if AP_NOTIFY_IS31FL3193_ENABLED

#include <AP_HAL/I2CDevice.h>
#include "RGBLed.h"

class IS31FL3193 : public RGBLed
{
public:
    IS31FL3193(uint8_t bus, uint8_t addr);
    ~IS31FL3193() { delete _dev; }

    bool init(void) override;
protected:
    bool hw_set_rgb(uint8_t r, uint8_t g, uint8_t b) override;

private:
    AP_HAL::I2CDevice *_dev;
    uint8_t _bus;
    uint8_t _addr;

    void _timer(void);
    bool write_leds(void);

    // init() writes rgb out to the part before the first _timer() runs. It
    // starts at off because NEW_NOTHROW returns zeroed memory.
    bool _need_update;
    uint8_t rgb[3];
    uint32_t _last_write_ms;
};

#endif  // AP_NOTIFY_IS31FL3193_ENABLED
