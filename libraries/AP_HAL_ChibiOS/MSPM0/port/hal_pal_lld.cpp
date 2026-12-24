// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"

// GPIOs exposed by the node. Peripheral pin mux is owned by each driver.
void mspm0_pal_mode(ioportid_t port, uint32_t mask, iomode_t mode)
{
    if (port != GPIOA && port != GPIOB) {
        return;
    }
    const struct { uint32_t bit, iomux; } pins[] = {
        {MSPM0_LED_PIN, MSPM0_LED_IOMUX},
        {MSPM0_CAN_SILENT_PIN, MSPM0_CAN_SILENT_IOMUX},
        {MSPM0_CAN_TX_PIN, MSPM0_CAN_TX_IOMUX}
    };
    for (const auto &pin : pins) {
        if ((pin.bit == MSPM0_CAN_SILENT_PIN) != (port == GPIOB) || !(mask & pin.bit)) {
            continue;
        }
        if (mode == PAL_MODE_OUTPUT_PUSHPULL || mode == PAL_MODE_OUTPUT_OPENDRAIN) {
            DL_GPIO_initDigitalOutput(pin.iomux);
            DL_GPIO_enableOutput(port, pin.bit);
        } else {
            DL_GPIO_disableOutput(port, pin.bit);
            DL_GPIO_initDigitalInput(pin.iomux);
        }
    }
}
