# Avian Automata 305AP Flight Controller

The 305AP is a flight controller designed and produced by [Avian Automata](https://www.avianautomata.com/products/305ap).

![Avian Automata 305AP](AvianAutomata-305AP.jpg)

## Features

- STM32H743VIH6 microcontroller
- Two IMUs, each either an ST LSM6DSV16X or a TDK InvenSense ICM-45686 (detected at boot)
- Bosch BMP581 barometer
- MEMSIC MMC5983MA compass
- 8 PWM / DShot outputs, all with bi-directional DShot
- 7 UARTs plus USB
- 2 CAN buses
- External I2C and SPI ports
- MicroSD card slot
- RGB LED and buzzer
- 5V and 9V regulators
- 2S to 6S battery input (6.4V to 25.2V)

## Mechanical

- Dimensions: 36.5 x 36.5 mm
- Mounting holes: 30.5 x 30.5 mm, M4 holes sized for M3 rubber vibration isolators
- Weight: 11g with microSD card

## Connectors

All connectors are JST-GH. The images below show each connector, pin 1 of each connector and the BOOT button. The pins of each connector count along the row from pin 1.

![Avian Automata 305AP top side connectors](AvianAutomata-305AP-top.jpg)

![Avian Automata 305AP bottom side connectors](AvianAutomata-305AP-bottom.jpg)

### Power

| Pin | Signal |
| --- | ------ |
| 1-3 | VBAT |
| 4-6 | GND |

### TELEM 1 and TELEM 2

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | TX |
| 3 | RX |
| 4 | CTS |
| 5 | RTS |
| 6 | GND |

### GPS

This is a 6-pin port, not the 10-pin Pixhawk GPS port.

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | TX |
| 3 | RX |
| 4 | I2C4 SCL |
| 5 | I2C4 SDA |
| 6 | GND |

### CAN 1 and CAN 2

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | CAN_H |
| 3 | CAN_L |
| 4 | GND |

### External I2C

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | I2C2 SCL |
| 3 | I2C2 SDA |
| 4 | GND |

In ArduPilot bus parameters such as ARSPD_BUS, the External I2C connector is bus 1 and the GPS connector is bus 2.

### External SPI

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | SPI4 SCK |
| 3 | SPI4 MISO |
| 4 | SPI4 MOSI |
| 5 | CS1 |
| 6 | CS2 |
| 7 | GND |

CS1 is configured for a PMW3901 optical flow sensor (set FLOW_TYPE to 2). CS2 is not currently used by ArduPilot.

### Motors

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | Current sense input |
| 3 | ESC telemetry |
| 4 | Output 1 |
| 5 | Output 2 |
| 6 | Output 3 |
| 7 | Output 4 |
| 8 | Output 5 |
| 9 | Output 6 |
| 10 | Output 7 |
| 11 | Output 8 |
| 12 | GND |

### VTX

| Pin | Signal |
| --- | ------ |
| 1 | 9V |
| 2 | GND |
| 3 | TX |
| 4 | RX |
| 5 | GND |
| 6 | SBUS out |

### RC IN

| Pin | Signal |
| --- | ------ |
| 1 | 5V |
| 2 | RC input |
| 3 | GND |

## UART Mapping

- SERIAL0 -> USB
- SERIAL1 -> UART4 (TELEM 1, MAVLink2, with RTS/CTS flow control)
- SERIAL2 -> UART7 (TELEM 2, MAVLink2, with RTS/CTS flow control)
- SERIAL3 -> USART6 (GPS)
- SERIAL4 -> USART2 (VTX connector, DisplayPort)
- SERIAL5 -> UART5 (RC IN connector, RC input, receive only)
- SERIAL6 -> USART1 (Motors connector, ESC telemetry, single wire)
- SERIAL7 -> USART3 (VTX connector SBUS out pin, transmit only, not used by default)

SERIAL5, SERIAL6 and SERIAL7 have no DMA.

## RC Input

RC input is on the RC IN connector, which is a single receive-only wire to UART5 (SERIAL5). It supports the ArduPilot serial RC protocols that only need the flight controller to receive. PPM is not supported. Receivers that wait for the flight controller to transmit first, such as listen-only SRXL2 receivers, do not work on this port and must be connected to TELEM 2 as described below.

Because the port is receive only, protocols that send telemetry back to the receiver (for example CRSF/ELRS) only work one way here. To get RC telemetry, connect the receiver to TELEM 2 instead, set [SERIAL2_PROTOCOL](https://ardupilot.org/copter/docs/parameters.html#serial2-protocol) to 23 and set [SERIAL5_PROTOCOL](https://ardupilot.org/copter/docs/parameters.html#serial5-protocol) to -1, then power cycle the board (see [Barometer](#barometer)). If SERIAL5_PROTOCOL is left at 23 the vehicle will not arm, because two ports are configured for RC input. A listen-only SRXL2 receiver also needs [RC_PROTOCOLS](https://ardupilot.org/copter/docs/parameters.html#rc-protocols) set to 256 (SRXL2 only), because the flight controller only starts the SRXL2 handshake when no other protocol is enabled. A single-wire receiver connects to the TELEM 2 TX pin, with [SERIAL2_OPTIONS](https://ardupilot.org/copter/docs/parameters.html#serial2-options) set to 4 (half duplex). See [RC Systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for details of each protocol.

## OSD Support

The board has no analog OSD. DisplayPort OSD is enabled by default on the VTX connector (SERIAL4) for use with an HD VTX.

Note: if SERIAL4_PROTOCOL is ever changed from MSP DisplayPort, OSD_TYPE must be set to 0.

The 9V pin on the VTX connector is only powered when the board runs from the battery, and is at battery voltage on 2S.

## PWM Output

The 305AP has 8 PWM outputs on the Motors connector. All outputs support DShot and bi-directional DShot.

The outputs are in 4 groups, and every output in a group must use the same output protocol:

- Outputs 1 and 2 in group 1
- Outputs 3 and 4 in group 2
- Outputs 5 and 6 in group 3
- Outputs 7 and 8 in group 4

ESC telemetry from pin 3 of the Motors connector is received on SERIAL6.

## GPIOs

| Pin | GPIO Number |
| --- | ----------- |
| Output 1 | 50 |
| Output 2 | 51 |
| Output 3 | 52 |
| Output 4 | 53 |
| Output 5 | 54 |
| Output 6 | 55 |
| Output 7 | 56 |
| Output 8 | 57 |

## IMUs

Each of the two IMU positions can hold either an LSM6DSV16X or an ICM-45686, and the firmware probes for both chips at each position. Each probe has its own bit in [INS_ENABLE_MASK](https://ardupilot.org/copter/docs/parameters.html#ins-enable-mask), so the bits do not match the parameter's "FirstIMU" and "SecondIMU" labels:

| Bit | Value | Probe |
| --- | ----- | ----- |
| 0 | 1 | IMU 1 as LSM6DSV16X |
| 1 | 2 | IMU 1 as ICM-45686 |
| 2 | 4 | IMU 2 as LSM6DSV16X |
| 3 | 8 | IMU 2 as ICM-45686 |

To use only IMU 1 set INS_ENABLE_MASK to 3, and to use only IMU 2 set it to 12.

## Battery Monitoring

The board measures battery voltage through an onboard divider. It has no onboard current sensor. Battery voltage monitoring is enabled by default:

- BATT_MONITOR 3
- BATT_VOLT_PIN 4
- BATT_VOLT_MULT 11.0

To measure current, connect an external analog current sensor to pin 2 of the Motors connector. The input expects a voltage proportional to current and passes through a 1:11 divider and an RC filter before the ADC, the same as the battery voltage input. Set:

- BATT_MONITOR 4
- BATT_CURR_PIN 13
- BATT_AMP_PERVLT to 11 times the sensor's amps per volt
- BATT_AMP_OFFSET to the sensor's zero-current voltage divided by 11

## Barometer

The barometer is a BMP581 on SPI. With the current BMP581 driver the barometer may not be detected after a reboot without removing power, for example after a parameter change or a firmware update, and the board then reports "Baro: unable to initialise driver". Power cycle the board to clear it. Starting from power-off is not affected.

## Compass

The board has an onboard MMC5983MA compass. The 5V pins on all connectors come from the board's 5V regulator, so a load on them that changes in flight can disturb the onboard compass. On such vehicles use an external compass, connected to the GPS connector (I2C4) or the external I2C connector (I2C2).

## CAN

The board has two CAN buses, on the CAN 1 and CAN 2 connectors. Both are fully terminated on the board, so do not add external termination. To use DroneCAN devices, set CAN_P1_DRIVER (CAN 1) and/or CAN_P2_DRIVER (CAN 2) to 1 and power cycle the board.

## Loading Firmware

Firmware for this board can be found on the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "AvianAutomata-305AP".

The board ships with the PX4 bootloader pre-installed, which is ArduPilot compatible and allows loading of "\*.apj" firmware files with any ArduPilot compatible ground station. After loading firmware through the PX4 bootloader, power cycle the board: ArduPilot does not start until power has been removed and reapplied.

If the bootloader is ever missing or damaged, hold the BOOT button ("B") while plugging in USB, then use STM32CubeProgrammer to load the "\*\*\*_with_bl.hex" file. This also installs the ArduPilot bootloader.

With the ArduPilot bootloader installed, firmware can also be loaded from the microSD card. Copy the "\*.abin" firmware file to the root of the card, rename it to "ardupilot.abin" and power on the board. The file is renamed to "ardupilot-flashed.abin" when it has been loaded.

Apart from the microSD card, the bootloader only accepts firmware over USB. The board has no SWD connector.

## Where to Buy

[Avian Automata](https://www.avianautomata.com/products/305ap)
