// SPDX-License-Identifier: GPL-3.0-or-later
#include "GPIO.h"
#include "native.h"

void MSPM0::GPIO::init() { pinMode(0, HAL_GPIO_OUTPUT); }

void MSPM0::GPIO::pinMode(uint8_t pin, uint8_t mode)
{
    if (!pin) {
        palClearPort(MSPM0_LED_PORT, MSPM0_LED_PIN);
        palSetGroupMode(MSPM0_LED_PORT, MSPM0_LED_PIN, 0,
                        mode == HAL_GPIO_OUTPUT ? PAL_MODE_OUTPUT_OPENDRAIN : PAL_MODE_INPUT);
    }
}

uint8_t MSPM0::GPIO::read(uint8_t pin)
{
    return !pin && (palReadPort(MSPM0_LED_PORT) & MSPM0_LED_PIN);
}

void MSPM0::GPIO::write(uint8_t pin, uint8_t value)
{
    if (!pin) {
        palWriteGroup(MSPM0_LED_PORT, MSPM0_LED_PIN, 0, value ? MSPM0_LED_PIN : 0U);
    }
}

void MSPM0::GPIO::toggle(uint8_t pin)
{
    if (!pin) {
        palTogglePort(MSPM0_LED_PORT, MSPM0_LED_PIN);
    }
}
