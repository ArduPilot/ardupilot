# SkyPulse HELIOS Flight Controller

The SkyPulse HELIOS combines an STM32H743 flight controller (FMU) and a Raspberry Pi Compute Module 5 companion computer in one enclosure. It is manufactured by [SkyPulse](https://shop.skypulse.com).

![SkyPulse HELIOS](SP-Helios.jpg)

## Where to Buy

[SkyPulse shop](https://shop.skypulse.com)

## Specifications

- Flight controller
  - STM32H743 32-bit processor, 400 MHz, 2 MB flash, 1 MB RAM
  - FRAM for parameter storage
  - microSD card slot for logging
- Sensors
  - Bosch BMI088, TDK ICM-45686 and TDK IIM-42652 IMUs
  - Bosch BMP390 barometer
  - Isentek IST8310 magnetometer
- Flight controller interfaces
  - USB-C port
  - 8 PWM outputs (PWM, OneShot, DShot, bi-directional DShot)
  - 6 UARTs, three with flow control, one connected to the companion computer
  - CAN
  - I2C
  - Analog battery voltage and current inputs
  - Safety switch input, buzzer and RGB LED
- Companion computer
  - Raspberry Pi Compute Module 5, 4 x Cortex-A76 at 2.4 GHz, 4 or 8 GB RAM, 32 or 64 GB eMMC
  - Wi-Fi and Bluetooth, Gigabit Ethernet, PCIe
  - 1 x USB 2.0, 2 x USB 3.0, 2 x MIPI CSI-2, micro HDMI, 14 GPIOs
- Power
  - 6 V to 36 V (2S to 6S) input on J5, dual redundant regulators
  - About 12 W at full load, 2.7 W at idle
- Size and weight
  - 45 x 65 x 28 mm
  - 96 g
  - 20 x 20 mm and 25 x 25 mm mounting holes

## Pinout

![SkyPulse HELIOS pinout](SP-Helios_pinout.png)

J1 to J4 are Molex Pico-Clasp 501189-3010 connectors. J5 (power input) is a Molex Nano-Fit 45130-0201.

### J1 - FMU1

| Pin | Signal | Pin | Signal |
|-----|--------|-----|--------|
| 1 | CH1 (PWM1) | 2 | GND |
| 3 | CH2 (PWM2) | 4 | GND |
| 5 | CH3 (PWM3) | 6 | GND |
| 7 | CH4 (PWM4) | 8 | USART6 TX (SERIAL4) |
| 9 | CH5 (PWM5) | 10 | USART6 RX (SERIAL4) |
| 11 | CH6 (PWM6) | 12 | USART6 CTS (SERIAL4) |
| 13 | CH7 (PWM7) | 14 | USART6 RTS (SERIAL4) |
| 15 | CH8 (PWM8) | 16 | FMU 3.3 V output |
| 17 | UART7 TX (SERIAL5) | 18 | Safety switch input |
| 19 | UART7 RX (SERIAL5) | 20 | GND |
| 21 | GND | 22 | GND |
| 23 | 5 V main | 24 | Battery voltage sense |
| 25 | CAN1 H | 26 | Battery current sense |
| 27 | CAN1 L | 28 | VDD_5V_BRICK |
| 29 | GND | 30 | VDD_5V_BRICK |

The battery voltage and current sense inputs accept at most 3.3 V. VDD_5V_BRICK is an optional power brick input that backs up the FMU supply. The pinout image also labels pins 8 to 14 with an SPI function; ArduPilot uses them as USART6.

### J2 - FMU2

| Pin | Signal | Pin | Signal |
|-----|--------|-----|--------|
| 1 | 3.3 V receiver supply | 2 | 5 V main |
| 3 | RC input | 4 | USART3 TX (SERIAL2) |
| 5 | RSSI input | 6 | USART3 RX (SERIAL2) |
| 7 | GND | 8 | USART3 CTS (SERIAL2) |
| 9 | 3.3 V receiver supply | 10 | USART3 RTS (SERIAL2) |
| 11 | UART8 TX (SERIAL6) | 12 | GND |
| 13 | UART8 RX (SERIAL6) | 14 | 5 V main |
| 15 | GND | 16 | USART2 TX (SERIAL1) |
| 17 | 5 V main | 18 | USART2 RX (SERIAL1) |
| 19 | UART4 TX (SERIAL3) | 20 | USART2 CTS (SERIAL1) |
| 21 | UART4 RX (SERIAL3) | 22 | USART2 RTS (SERIAL1) |
| 23 | I2C1 SCL | 24 | GND |
| 25 | I2C1 SDA | 26 | USB VBUS |
| 27 | GND | 28 | FMU USB D- |
| 29 | GND | 30 | FMU USB D+ |

The RC input (pin 3) and RSSI input (pin 5) pins are not connected to the FMU; leave them unconnected and connect the receiver to UART8 (see [RC Input](#rc-input)). The USB pins on J2 are the same FMU USB port as the USB-C connector.

J3 (interface) and J4 (GPIO) belong to the companion computer and are shown in the pinout image.

## UART Mapping

All UARTs have DMA on both TX and RX, except UART7 RX (ESC telemetry).

| Port | UART | Connector | Default protocol | Notes |
|------|------|-----------|------------------|-------|
| SERIAL0 | USB | USB-C, J2 | MAVLink2 | |
| SERIAL1 | USART2 | J2 | MAVLink2 | Telemetry 1, flow control |
| SERIAL2 | USART3 | J2 | GPS | Flow control |
| SERIAL3 | UART4 | Companion computer, J2 | MAVLink2, 921600 baud | Connected to the Raspberry Pi CM5 |
| SERIAL4 | USART6 | J1 | None | Recommended for telemetry 2 (set `SERIAL4_PROTOCOL` to 2), flow control |
| SERIAL5 | UART7 | J1 | ESC Telemetry | |
| SERIAL6 | UART8 | J2 | RCIN | |
| SERIAL7 | USB | USB-C, J2 | MAVLink2 | Second USB interface |

Flow control on SERIAL1, SERIAL2 and SERIAL4 defaults to auto-detect (`BRD_SER1_RTSCTS`, `BRD_SER2_RTSCTS` and `BRD_SER4_RTSCTS` = 2). Set them to 1 to force flow control on, or to 0 to turn it off.

## Companion Computer

UART4 (SERIAL3) connects the FMU to the onboard Raspberry Pi CM5 (CM_TX and CM_RX on J4) and defaults to MAVLink2 at 921600 baud. The same UART is also on J2 pins 19 and 21, so do not connect another device there while the CM5 uses it.

## RC Input

UART8 (SERIAL6) defaults to RC input (`SERIAL6_PROTOCOL` 23) and supports all ArduPilot serial RC protocols. Connect the receiver to TX8 and RX8 on J2, using a 3.3 V receiver supply pin for power.

- CRSF/ELRS: use the default settings.
- FPort: connect to TX8 (Frsky_OUT) and set `SERIAL6_OPTIONS` to 7.
- SRXL2: set `SERIAL6_OPTIONS` to 4 and connect only TX8.

Any UART can be used for RC input instead; see [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html).

## PWM Outputs

The HELIOS has 8 PWM outputs on J1. All outputs support PWM, OneShot, DShot and bi-directional DShot. Bi-directional DShot is enabled per output with `SERVO_BLH_BDMASK`.

The outputs are in 3 groups:

- Outputs 1 to 4 in group 1 (TIM2)
- Outputs 5 and 6 in group 2 (TIM3)
- Outputs 7 and 8 in group 3 (TIM4)

Channels within the same group must use the same output rate. If any channel in a group uses DShot, all channels in that group must use DShot.

## GPIOs

| Pin | GPIO number |
|-----|-------------|
| CH1 (PWM1) | 50 |
| CH2 (PWM2) | 51 |
| CH3 (PWM3) | 52 |
| CH4 (PWM4) | 53 |
| CH5 (PWM5) | 54 |
| CH6 (PWM6) | 55 |
| CH7 (PWM7) | 56 |
| CH8 (PWM8) | 57 |
| Buzzer | 77 |

## Battery Monitoring

Connect an analog power module to the battery voltage and current sense pins on J1 (maximum 3.3 V on each). The analog battery monitor is enabled by default, scaled for a standard 10.1 V/V and 17 A/V power module.

The default battery parameters are:

- `BATT_MONITOR` 4
- `BATT_VOLT_PIN` 2
- `BATT_CURR_PIN` 4
- `BATT_VOLT_MULT` 10.1
- `BATT_AMP_PERVLT` 17.0

Adjust `BATT_VOLT_MULT` and `BATT_AMP_PERVLT` to match your power module.

## CAN

CAN1 is on J1 pins 25 (CAN H) and 27 (CAN L). CAN is disabled by default: set `CAN_P1_DRIVER` to 1 and reboot. `CAN_D1_PROTOCOL` defaults to DroneCAN. For a DroneCAN GPS, also set `GPS1_TYPE` to 9.

CAN2 is not brought out to a connector.

## Compass

The HELIOS has an onboard IST8310 compass. Because of interference from the board and its power wiring, an external compass, usually part of a GPS/compass module, is recommended. External I2C compasses on the J2 I2C pins are detected automatically.

## IMU Orientation

The default IMU orientation is for the board mounted with the heatsink facing up. For other mountings, set `AHRS_ORIENTATION`.

## Firmware

Firmware for the HELIOS is available from the [ArduPilot Firmware Server](https://firmware.ardupilot.org) under the `SP-Helios` target.

## Loading Firmware

The HELIOS ships with an ArduPilot-compatible bootloader, so firmware updates use the `*.apj` files and any ArduPilot-compatible ground station. The bootloader itself can be updated over USB with `MAV_CMD_FLASH_BOOTLOADER`, for example the MAVProxy `flashbootloader` command. Do not remove power while the bootloader is being written.

Current HELIOS units ship with a board ID 1767 bootloader and load this target's firmware directly. Only some older units have a bootloader with SkyPulse's board ID 767, for which ground stations refuse this target's `*.apj`. To move such a unit, upload the firmware once with `Tools/scripts/uploader.py --force`, then write the new bootloader with `MAV_CMD_FLASH_BOOTLOADER` as above. Parameters and calibration are kept. SkyPulse's 4.5 and 4.6 firmware uses SERIAL4 (USART6, J1) for RC input, while this target uses SERIAL6 (UART8, J2): when moving from it, either connect the receiver to J2 and check that `SERIAL4_PROTOCOL` is not 23, or keep it on J1 with `SERIAL4_PROTOCOL` 23 and set `SERIAL6_PROTOCOL` to -1.

If the bootloader is ever damaged, the FMU can be recovered with DFU: hold the FMU boot button while connecting USB, then load the `*_with_bl.hex` firmware with STM32CubeProgrammer. The boot button is inside the case, so contact [SkyPulse](https://shop.skypulse.com) before opening it.
