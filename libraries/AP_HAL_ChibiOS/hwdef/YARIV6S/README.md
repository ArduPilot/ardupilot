# YARI V6S Flight Controller

The [YARI V6S](https://yarirobotics.com/product/yariv6s-fc/) is an affordable flight controller based on the Pixhawk FMUv6 architecture. It is intended for students, academic teams, and researchers who need a modern STM32H743-based platform with ArduPilot firmware.

It is a practical replacement for older Pixhawk 2.4.8-era FMUv3 controllers in projects that require current-generation hardware. YARI V6S is deliberately a single-sensor design: it does not include redundant sensors, sensor heating, or vibration isolation. Choose YARI V6X instead when your vehicle requires those redundancy and robustness features.

Product documentation, connector pinouts, setup instructions, and downloads are available from the [YARI V6S documentation](https://docs.yarirobotics.com/products/flight-controllers/yari-v6s/).

![YARI V6S flight controller](yariv6s-product.jpg)

## Features

- STM32H743 processor, with 2 MB flash and 1 MB RAM
- ICM-45686 IMU
- BMP581 barometer
- IST8310 magnetometer
- FRAM parameter storage and microSD logging
- Three TELEM ports, two GPS ports, UART, RC input, CAN, I2C, ADC, USB-C, and USB JST-GH
- Twelve PWM outputs; DMA-backed bidirectional DShot and ESC RPM telemetry are supported on outputs 1-8

## Where to Buy

[YARI Robotics](https://yarirobotics.com/product/yariv6s-fc/)

## UART Mapping

| ArduPilot serial port | Interface | Peripheral port | Default protocol |
| --- | --- | --- | --- |
| SERIAL0 | OTG1 | USB | MAVLink2 |
| SERIAL1 | UART7 | TEL1 | MAVLink2 |
| SERIAL2 | UART5 | TEL2 | MAVLink2 |
| SERIAL3 | USART1 | GPS1 | GPS |
| SERIAL4 | UART8 | GPS2 | GPS |
| SERIAL5 | USART2 | TEL3 | None |
| SERIAL6 | UART4 | UART | None |
| SERIAL7 | USART3 | FMU DEBUG | None |
| SERIAL8 | USART6 | RC | RC input |
| SERIAL9 | OTG2 | USB | MAVLink2 |

All UARTs use DMA. TEL1, TEL2, and TEL3 include RTS/CTS hardware flow-control signals. SERIAL8_PROTOCOL defaults to 23 for the RC receiver connection.

## PWM Outputs

The YARI V6S provides twelve PWM outputs in three groups:

- Outputs 1-4: group 1
- Outputs 5-8: group 2
- Outputs 9-12: group 3

Outputs 1-8 support PWM, DShot and bidirectional DShot. Outputs 9-12 support PWM only. Channels within the same group need to use the same output rate. If any channel in a group uses DShot, all channels in the group need to use DShot.

PWM outputs 1-12 can be used as GPIOs after setting the corresponding SERVOx_FUNCTION to -1. Their GPIO numbers are 50-61 respectively.

## RC Input

The PPM input can be used with PPM and other ArduPilot-supported unidirectional receiver protocols. FPort connected to this input provides RC control without telemetry.

The 3-pin servo-rail RC IN input uses USART6 RX and supports serial RC input such as SBUS. The JST-GH RC port exposes both USART6 TX and RX for bidirectional or half-duplex receiver protocols including CRSF, ELRS, FPort, and SRXL2. These receiver inputs share USART6 RX; use only one at a time.

USART6 is SERIAL8 and defaults to SERIAL8_PROTOCOL = 23 (RCIN). For receiver telemetry and the protocol-specific connection mode, configure SERIAL8_OPTIONS as follows:

- FPort: 15; connect only the RX pin
- CRSF or ELRS: 0
- SRXL2: 4; connect only the TX pin

Any available UART can be configured for serial RC protocols, but SERIAL8_PROTOCOL must first be changed from 23 to avoid configuring multiple RC input ports. PPM requires the dedicated timer-capture input. See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for receiver-specific wiring and configuration details.

## Battery Monitoring

The default battery monitor configuration supports an INA2xx digital power module on I2C bus 1:

- BATT_MONITOR = 21
- BATT_I2C_BUS = 1
- BATT_I2C_ADDR = 0

## Sensors and I2C

The internal BMP581 barometer and IST8310 compass are connected to the internal I2C bus. GPS1, GPS2, and the external I2C connector provide additional I2C buses for compatible GNSS, compass, and sensor modules. The YARI V6S autopilot has a built-in compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination. GPS1 and POWER1 share I2C bus 1 (I2C1), GPS2 uses I2C bus 2 (I2C2), and the I2C connector uses I2C bus 3 (I2C3).

External BMP581 barometers are probed on all external I2C buses by default (BARO_PROBE_EXT = 8192). To use a different external barometer, set BARO_PROBE_EXT to its type, and BARO_EXT_BUS to its I2C bus if needed, then reboot.

## Analog Inputs

The ADC connector exposes one 6.6 V-tolerant input and one 3.3 V input:

- 6.6 V input: ArduPilot analog pin 12
- 3.3 V input: ArduPilot analog pin 13

## CAN

The board provides one CAN interface. The CAN driver is enabled by default with CAN_P1_DRIVER = 1 for DroneCAN peripherals.

## Firmware

Firmware for the YARI V6S is available from the [ArduPilot Firmware Server](https://firmware.ardupilot.org) under the `YARIV6S` target.

## Loading Firmware

The board comes pre-installed with an ArduPilot-compatible bootloader, allowing the loading of `.apj` firmware files with any ArduPilot-compatible ground station.

## Dimensions

![YARI V6S dimensions](yariv6s-dimensions.jpg)

## Pinout

![YARI V6S pinout](yariv6s-pinout.jpg)
