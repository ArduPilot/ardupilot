# Lectron H7 Core Flight Controller

![Lectron H7 Core](h7-core.png)

![Lectron H7 Core front](h7-core-front.png)

![Lectron H7 Core back](h7-core-back.png)

The Lectron H7 Core is a flight controller designed by [Lectron](https://lectrontech.com/). It follows the Pixhawk Autopilot FMUv6X standard: an STM32H753 FMU module plugs into a carrier (base) board through the Pixhawk Autopilot Bus (PAB) connector. The FMU module carries triple redundant IMUs, dual barometers, a magnetometer, IMU heating, FRAM and the Ethernet PHY. An STM32F103 IO co-processor on the carrier board handles RC input and the M1-M8 PWM outputs.

![Lectron H7 Core FMU module and PAB connector](h7-core-module.png)

## Where to Buy

For pricing and purchasing information, please [contact Lectron](https://lectrontech.com/contact-us/).

## Specifications

- **Processor**
  - STM32H753 32-bit processor (FMU), Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM
  - STM32F103 IO co-processor (IOMCU), Arm Cortex-M3, 72 MHz
- **Sensors**
  - InvenSense ICM-45686 IMU (accel, gyro)
  - Bosch BMI088 IMU (accel, gyro)
  - InvenSense ICM-42688-P IMU (accel, gyro)
  - Bosch BMP581 barometer
  - TE MS5611 barometer
  - Bosch BMM350 magnetometer
- **Onboard storage**
  - FM25V02A FRAM for parameter storage
  - 2x 24LC64 EEPROM (one on the FMU module, one on the carrier board)
  - microSD card for logging
- **Power**
  - Input voltage: 5 V on POWER A and POWER B
  - 5V peripheral outputs: 1.5 A total
- **Interfaces**
  - 7x UARTs available for customer use (TELEM1, TELEM2, TELEM3, GPS1, GPS2, UART4, FMU DEBUG)
  - 16x PWM outputs (M1-M8 from the IOMCU, A1-A8 from the FMU)
  - DSM/SBUS RC input and S.BUS output (on the IOMCU)
  - 3x external I2C buses
  - 2x CAN buses
  - External SPI port (SPI6) with 2 chip selects, 2 data-ready inputs, reset and sync lines
  - USB Type-C port and JST-GH USB port
  - 10/100 Mbps Ethernet (LAN8742A PHY)
  - AD&IO port with 2 analog inputs, FMU_CAP1 and nARMED
  - 2x power ports (POWER A, POWER B) for I2C digital power modules
  - Buzzer, safety switch and safety LED (on the GPS1 port)
- **Size and Dimensions**
  - Weight: 110 g
  - Dimensions: 83.1 x 44.6 x 27.85 mm
  - Mounting: 4x M2, 54.0 x 26.0 mm hole spacing
  - Operating temperature: -40 to 70 C

![Lectron H7 Core dimensions](h7-core-dimension.png)

## Pinout

![Lectron H7 Core connectors 1-14](h7-core-1.png)

![Lectron H7 Core connectors 15-19](h7-core-2.png)

![Lectron H7 Core pinout](h7-core-pinouts.png)

See [Connectors](#connectors) for connector types.

## UART Mapping

Default mapping and protocols are shown below.

| Serial # | UART   | Protocol | Port      | Function                                    | Notes                               |
| -------- | ------ | -------- | --------- | ------------------------------------------- | ----------------------------------- |
| SERIAL0  | OTG1   | MAVLink2 | USB       | USB                                         | USB Type-C and JST-GH USB ports     |
| SERIAL1  | UART7  | MAVLink2 | TELEM1    | Telemetry port                              | RTS/CTS pins                        |
| SERIAL2  | UART5  | MAVLink2 | TELEM2    | Telemetry port                              | RTS/CTS pins                        |
| SERIAL3  | USART1 | GPS      | GPS1      | GPS, Mag, Safety Switch, Safety LED, Buzzer |                                     |
| SERIAL4  | UART8  | GPS      | GPS2      | GPS, Mag                                    |                                     |
| SERIAL5  | USART2 | None     | TELEM3    | Telemetry port                              | RTS/CTS pins                        |
| SERIAL6  | UART4  | None     | UART4     | User                                        | Same connector as I2C3 and NFC_GPIO |
| SERIAL7  | USART3 | None     | FMU DEBUG | Debug                                       | No DMA                              |

- USART6 provides the internal link between the FMU and the IO co-processor (IOMCU) and is not available as a serial port.
- The USART3 connector is labelled FMU DEBUG, but is available as a general purpose UART with ArduPilot. Its PH11 pin carries the same signal as the A3 output.
- All UARTs except USART3 are DMA capable.

## RC Input

The DSM/SBUS RC connector (`5V / RC IN / RC OUT / 3V3 / GND`) is connected to the IO co-processor. RC IN can be used for all ArduPilot supported unidirectional receiver protocols, such as PPM, S.BUS and DSM. The 3V3 pin supplies Spektrum DSM satellite receivers. RC OUT provides an S.BUS output, enabled with the `BRD_SBUS_OUT` parameter.

FPort connected to RC IN provides RC only, without telemetry. CRSF/ELRS and SRXL2 need a true bi-directional UART and cannot be used on RC IN.

To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART, such as TELEM1 (SERIAL1), and set the SERIALn parameters of the UART used. CRSF/ELRS needs a UART with DMA for reliable operation; every UART except FMU DEBUG (SERIAL7) has DMA.

`SERIALn_PROTOCOL` should be set to `23` (RCIN).

- FPort requires `SERIALn_OPTIONS` be set to `15` and connects only the RX pin.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## PWM Output

The Lectron H7 Core has 16 PWM outputs, labelled M1-M8 and A1-A8 on the board. Outputs within the same timer group need to use the same output rate and protocol. If any output in a group uses DShot then all outputs in the group need to use DShot.

### M1-M8 (IOMCU)

M1-M8 are driven by the IO co-processor and are SERVO1-8 in ArduPilot. They support PWM only; DShot is not supported.

| Output | Timer / Channel | DShot | Bi-dir DShot |
| ------ | --------------- | ----- | ------------ |
| M1     | TIM2_CH1        | No    | No           |
| M2     | TIM2_CH2        | No    | No           |
| M3     | TIM4_CH3        | No    | No           |
| M4     | TIM4_CH4        | No    | No           |
| M5     | TIM3_CH1        | No    | No           |
| M6     | TIM3_CH2        | No    | No           |
| M7     | TIM3_CH3        | No    | No           |
| M8     | TIM3_CH4        | No    | No           |

### A1-A8 (FMU)

A1-A8 are driven directly by the FMU and are SERVO9-16 in ArduPilot. A1-A6 support DShot, and A1-A4 also support Bi-Directional DShot. A7-A8 do not support DShot.

| Output | Timer / Channel | DShot | Bi-dir DShot |
| ------ | --------------- | ----- | ------------ |
| A1     | TIM5_CH4        | Yes   | Yes          |
| A2     | TIM5_CH3        | Yes   | Yes          |
| A3     | TIM5_CH2        | Yes   | Yes          |
| A4     | TIM5_CH1        | Yes   | Yes          |
| A5     | TIM4_CH2        | Yes   | No           |
| A6     | TIM4_CH3        | Yes   | No           |
| A7     | TIM12_CH1       | No    | No           |
| A8     | TIM12_CH2       | No    | No           |

To enable Bi-Directional DShot on A1-A4 (SERVO9-12), set `SERVO_BLH_MASK` and `SERVO_BLH_BDMASK` to `3840` and select a DShot protocol with `SERVO_BLH_OTYPE` (or `MOT_PWM_TYPE` if they are multicopter motors).

## Battery Monitoring

The board has no onboard voltage or current sensor. It has two power ports for external I2C digital power modules: POWER A on I2C1 and POWER B on I2C2.

The board is configured by default for an INA2xx (INA226, INA228, INA238) based power module on POWER A:

- `BATT_MONITOR` = 21
- `BATT_I2C_BUS` = 1
- `BATT_I2C_ADDR` = 0 (probe the supported addresses)

For a second power module on POWER B, set:

- `BATT2_MONITOR` = 21
- `BATT2_I2C_BUS` = 2
- `BATT2_I2C_ADDR` = 0

## I2C Bus Mapping

| ArduPilot Bus | I2C  | Connected to                                                   | Type     |
| ------------- | ---- | -------------------------------------------------------------- | -------- |
| 0             | I2C4 | BMP581, BMM350, 24LC64 EEPROM (FMU module)                     | Internal |
| 1             | I2C1 | GPS1 connector, POWER A connector                              | External |
| 2             | I2C2 | MS5611, GPS2 connector, POWER B connector                      | External |
| 3             | I2C3 | I2C3 connector, UART4 connector, 24LC64 EEPROM (carrier board) | External |

External compasses are probed on buses 1-3.

## Compass

The Lectron H7 Core has a built-in BMM350 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## IMU Heater

The IMU heater target temperature is set with the `BRD_HEAT_TARG` parameter, in degrees C. The default is 45 C.

## Ethernet

The board has a 10/100 Mbps Ethernet interface on the ETH connector, using a LAN8742A PHY.

Networking is disabled by default. To use it, set `NET_ENABLE` = 1 and reboot. DHCP is enabled by default; for a static address set `NET_DHCP` = 0 and configure `NET_IPADDR0-3`, `NET_NETMASK`, and `NET_GWADDR0-3`. Then configure a network port, for example MAVLink over UDP:

- `NET_P1_TYPE` = 1 (UDP client)
- `NET_P1_PROTOCOL` = 2 (MAVLink2)
- `NET_P1_IP0-3` = IP address of the GCS or companion computer
- `NET_P1_PORT` = 14550

See [Ethernet/Networking](https://ardupilot.org/copter/docs/common-network.html) for details.

## CAN

The Lectron H7 Core has two independent CAN buses on the CAN1 and CAN2 connectors.

CAN is disabled by default. To use DroneCAN devices, set `CAN_P1_DRIVER` = 1 (CAN1) and/or `CAN_P2_DRIVER` = 1 (CAN2), then reboot. See [DroneCAN Setup](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html) for details.

## External SPI

SPI6 is available on the SPI6 connector with two chip selects, two data-ready inputs, a reset line and a sync line. The two chip selects are available as the `external0` (CS1) and `external1` (CS2) SPI devices.

## GPIOs

The A1-A8 PWM outputs and some other pins can be used as GPIOs (relays, buttons, RPM etc). To use an output as a GPIO, set its `SERVOx_FUNCTION` to -1. See [GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

The numbering of the GPIOs for PIN variables in ArduPilot is:

- A1 50
- A2 51
- A3 52
- A4 53
- A5 54
- A6 55
- A7 56
- A8 57
- FMU_CAP1 58 (AD&IO connector)
- NFC_GPIO 60 (UART4 and FMU DEBUG connectors)
- SPI NRST 70 (SPI6 connector)
- SPI SYNC 71 (SPI6 connector)
- M1 101
- M2 102
- M3 103
- M4 104
- M5 105
- M6 106
- M7 107
- M8 108

The nARMED pin on the AD&IO connector is an output that is driven low while the vehicle is armed.

The AD&IO connector also has two recovery inputs. Both are active high; connect them to 3.3 V to activate them:

- FMU_BOOTLOADER: drives the FMU's BOOT0 pin through an OR gate. Hold it high while powering up or resetting the board to start the STM32H753 in its built-in USB DFU bootloader, for example to restore a corrupted bootloader by flashing `*_with_bl.hex`.
- FMU_RST_REQ: drives the FMU reset line through an open-drain gate. Pulling it high holds the FMU in reset; releasing it restarts the FMU.

The IO DEBUG connector is the debug port of the IO co-processor (SWD, debug UART and reset). Its GPIO1 and GPIO2 pins belong to the IO co-processor and cannot be used as ArduPilot GPIOs.

## Analog Inputs

The Lectron H7 Core has the following analog inputs on the AD&IO connector:

- ADC Pin12 -> ADC1_6V6 (up to 6.6 V)
- ADC Pin13 -> ADC1_3V3 (up to 3.3 V)

## Connectors

Unless otherwise noted, all connectors are JST-GH (1.25 mm pitch). Exceptions:

- POWER A and POWER B: 6-pin Molex CLIK-Mate
- PWM outputs (M1-M8, A1-A8): 2.54 mm pin headers
- FMU DEBUG and IO DEBUG (PAB standard): JST-SH
- USB: Type-C (a JST-GH USB port is also provided)

## Typical Wiring Diagram

![Lectron H7 Core wiring diagram](h7-core-wiring.png)

## Loading Firmware

Firmware for this board can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-H7-Core".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.
