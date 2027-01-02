// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// Requires <ti/driverlib/driverlib.h> and the MSPM0_CAN_* pin defines from hwdef.

// Keep the node off the bus while MCAN is not running: the active-high CAN_SILENT
// pin puts the transceiver in silent mode and CANTX is driven recessive (high).
// Pins are left high-impedance by reset, so this runs as early as possible in both
// the bootloader and the application. The output level is set before the driver is
// enabled so the pins never glitch low.
static inline void mspm0_can_pins_quiet(void)
{
    DL_GPIO_setPins(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);
    DL_GPIO_initDigitalOutput(MSPM0_CAN_SILENT_IOMUX);
    DL_GPIO_enableOutput(MSPM0_CAN_SILENT_PORT, MSPM0_CAN_SILENT_PIN);

    DL_GPIO_setPins(MSPM0_CAN_TX_PORT, MSPM0_CAN_TX_PIN);
    DL_GPIO_initDigitalOutput(MSPM0_CAN_TX_IOMUX);
    DL_GPIO_enableOutput(MSPM0_CAN_TX_PORT, MSPM0_CAN_TX_PIN);
}
