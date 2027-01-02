# HAKRC H743 Flight Controller

The HAKRC H743 is an STM32H743 flight controller from HAKRC with dual IMUs, eight UARTs, CAN, analog OSD and microSD logging. The ArduPilot target is `HAKRCH743`. Check the input voltage range for your variant on the manufacturer's [8S product page](https://www.hakrc.com/hakrc-8s-h743-flight-controller.html) or [12S product page](https://www.hakrc.com/hakrc-12s-h743-flight-controller.html).

## Features

- MCU - STM32H743 32-bit processor running at 480 MHz
- 2 MB internal flash
- Two ICM42688 IMUs on the versions listed by HAKRC
- Barometer (the firmware probes SPL06 and DPS310)
- AT7456E analog OSD
- microSD card slot
- 8 UARTs
- 1 CAN bus
- 13 PWM outputs, including the LED output
- Two analog battery monitor inputs
- Analog RSSI input
- Analog airspeed input
- Switchable VTX / camera GPIOs

## Pinout

The diagram shows the HAKRC H743 12S variant. Use the pad labels in the diagram and the ArduPilot UART mapping below when wiring.

![HAKRC H743 12S pinout and wiring](HAKRCH743-pinout.png)

## UART Mapping

The Rn (RXn) and Tn (TXn) labels indicate the receive and transmit pins for UARTn.

| ArduPilot port | Interface | Default protocol |
| --- | --- | --- |
| SERIAL0 | USB virtual serial port 1 | MAVLink2 |
| SERIAL1 | USART1 | MAVLink2 |
| SERIAL2 | USART2 | MAVLink2 |
| SERIAL3 | USART3 | GPS (primary) |
| SERIAL4 | UART4 | GPS (secondary) |
| SERIAL5 | UART5 | RC input |
| SERIAL6 | USART6 | None |
| SERIAL7 | UART7 | None |
| SERIAL8 | UART8 | None |
| SERIAL9 | USB virtual serial port 2 | MAVLink2 |

UARTs 1-7 use DMA for RX. UART8 and UART TX do not use DMA in this target.

## RC Input

The default RC input is configured on UART5. It supports all unidirectional ArduPilot-compatible protocols, except PPM. Receivers using bi-directional protocols such as CRSF/ELRS should be connected to both TX5 and RX5.

- For FPort, see the wiring and inversion settings in [FPort Receivers](https://ardupilot.org/copter/docs/common-FPort-receivers.html).
- CRSF/ELRS uses both TX5 and RX5 for RC input and telemetry.
- SRXL2 uses TX5 with `SERIAL5_OPTIONS = 4` for half duplex.

To move RC input, set `SERIALn_PROTOCOL = 23` on a spare UART and change `SERIAL5_PROTOCOL` to a different value.

## FrSky Telemetry

For FrSky S.Port passthrough telemetry on USART1, connect the S.Port signal to TX1 and set the following parameters.

- `SERIAL1_PROTOCOL = 10`
- `SERIAL1_OPTIONS = 7`

## OSD Support

The built-in AT7456E (MAX7456-compatible) analog OSD is enabled by default with `OSD_TYPE = 1`. For simultaneous MSP DisplayPort, set `OSD_TYPE2 = 5` and `SERIALn_PROTOCOL = 42` on a spare UART.

## PWM Output

The 13 PWM outputs are in five timer groups. Outputs in the same group share a protocol and rate.

| Outputs | Timer | Supported use in this target |
| --- | --- | --- |
| 1-4 | TIM2 | PWM or DShot, including bidirectional DShot |
| 5-8 | TIM4 | PWM |
| 9-10 | TIM3 | PWM |
| 11-12 | TIM15 | PWM (servo outputs) |
| 13 | TIM1 | PWM or serial LED strip when configured |

TIM4, TIM3 and TIM15 lack the timer update DMA allocation required for DShot.

## Battery Monitoring

The board provides inputs for two analog battery monitors. Follow the input voltage rating for your board variant and calibrate the scaling to the connected sensors.

The default battery parameters are:

- `BATT_MONITOR = 4`
- `BATT_VOLT_PIN = 10`
- `BATT_CURR_PIN = 11`
- `BATT_VOLT_MULT = 11.0`
- `BATT_AMP_PERVLT = 40.0`

To use the second monitor, set `BATT2_MONITOR = 4` and reboot. Its pin and scale defaults are below.

- `BATT2_VOLT_PIN = 18`
- `BATT2_CURR_PIN = 7`
- `BATT2_VOLT_MULT = 11.0`
- `BATT2_AMP_PERVLT = 40.0`

## Analog RSSI and Airspeed Inputs

Analog RSSI uses `RSSI_ANA_PIN = 8`. Set `RSSI_TYPE = 1` to enable analog RSSI.

The analog airspeed input uses `ARSPD_PIN = 4`.

## CAN

The HAKRC H743-12S has a CAN port for DroneCAN peripherals such as GPS, compass, airspeed, and rangefinder. GPIO 70 controls the CAN1 silent line; it is driven low at boot so CAN1 is active by default.

## Compass

The board has no built-in compass. Connect an external compass to the I2C2 magnetometer connector shown in the pinout. The firmware probes for supported I2C compasses.

## VTX / Peripheral Power Control

GPIO 81 (PINIO1) controls VTX/peripheral power. GPIO 82 (PINIO2) controls the camera switch. Both pins are driven high at boot. To control either pin as a relay, set `RELAYn_FUNCTION = 1` and assign its GPIO number to `RELAYn_PIN`.

## Loading Firmware

When published, firmware for this board will appear in `HAKRCH743` folders on the [ArduPilot firmware server](https://firmware.ardupilot.org).

For the first installation, hold BOOT while connecting USB to enter DFU mode, then flash the `*_with_bl.hex` firmware.

Once the ArduPilot bootloader is installed, use the `.apj` firmware file for updates from a compatible ground station.

For a [microSD update](https://ardupilot.org/copter/docs/common-install-sdcard.html), place the board's `.abin` firmware in the card root as `ardupilot.abin`, then power-cycle the board. The standard target build currently requires adding `env BUILD_ABIN True` to `hwdef.dat` before rebuilding to produce an `.abin` file.
