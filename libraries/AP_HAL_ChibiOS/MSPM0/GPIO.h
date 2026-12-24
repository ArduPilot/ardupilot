// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL_Empty/GPIO.h>

namespace MSPM0 {

class GPIO : public Empty::GPIO {
public:
    void init() override;
    void pinMode(uint8_t pin, uint8_t mode) override;
    uint8_t read(uint8_t pin) override;
    void write(uint8_t pin, uint8_t value) override;
    void toggle(uint8_t pin) override;
};

}
