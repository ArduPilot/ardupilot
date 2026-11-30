# Lectron H7 Matrix Flight Controller

![Lectron H7 Matrix](h7-matrix.png)

![Lectron H7 Matrix top](h7-matrix-1.png)

The Lectron H7 Matrix is a compact standalone flight controller designed by [Lectron](https://lectrontech.com/) for platforms that need a large number of PWM outputs. It provides 14 FMU PWM outputs, two CAN buses and 100 Mbps Ethernet on an STM32H753 processor.

## Where to Buy

For pricing and purchasing information, please [contact Lectron](https://lectrontech.com/contact-us/).

## Specifications

- **Processor**
  - STM32H753 32-bit processor, Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM
- **Sensors**
  - InvenSense ICM-45686 IMU (accel, gyro), SPI1
  - InvenSense ICM-42688-P IMU (accel, gyro), SPI2
  - Bosch BMP581 barometer, I2C2
  - iSentek IST8310 magnetometer, I2C4
- **Onboard storage**
  - FM25V02A FRAM (SPI5) for parameter storage
  - AT24C02D EEPROM (I2C3)
  - microSD card for logging
- **Power**
  - Input voltage: 5 V to 5.5 V on the POWER IN connector
- **Interfaces**
  - 6x UARTs available for customer use (TELEM1, TELEM2, GPS1, GPS2, UART4, DEBUG)
  - 14x PWM outputs (M1-M14), 9 of them DShot capable and 4 bi-directional DShot capable
  - RC input (SBUS RC)
  - 2x external I2C buses (I2C2 connector, I2C3 on the UART4 connector)
  - 2x CAN buses on three connectors (CAN 1A, CAN 1B, CAN 2)
  - 10/100 Mbps Ethernet (LAN8742A PHY)
  - USB Type-C
  - Buzzer, safety switch and safety LED (on the GPS1 connector)
- **Size and Dimensions**
  - Weight: 35 g
  - Dimensions: 40.1 x 39.5 x 18.0 mm
  - Mounting: 4x M2, 25.78 x 33.90 mm hole spacing
  - Operating temperature: -25 to 85 C

![Lectron H7 Matrix dimensions](h7-matrix-dimension.png)

## Pinout

![Lectron H7 Matrix connectors 1-12](h7-matrix-front.png)

![Lectron H7 Matrix connectors 13-14](h7-matrix-back.png)

![Lectron H7 Matrix pinout](h7-matrix-pinouts.png)

On every connector, Pin 1 is the first row of the pinout table and the square in the connector strip. Use the image below to locate Pin 1 on the physical JST-GH connector before wiring.

![JST-GH connector Pin 1 identification](jst-gh-pin1.png)

See [Connectors](#connectors) for connector types.

## UART Mapping

Default mapping and protocols are shown below.

| Serial # | UART   | Protocol | Port   | Function                                    | Notes                             |
| -------- | ------ | -------- | ------ | ------------------------------------------- | --------------------------------- |
| SERIAL0  | OTG1   | MAVLink2 | USB    | USB                                         | USB Type-C                        |
| SERIAL1  | UART7  | MAVLink2 | TELEM1 | Telemetry port                              | RTS/CTS pins                      |
| SERIAL2  | UART5  | MAVLink2 | TELEM2 | Telemetry port                              | RTS/CTS pins                      |
| SERIAL3  | USART1 | GPS      | GPS1   | GPS, Mag, Safety Switch, Safety LED, Buzzer |                                   |
| SERIAL4  | UART8  | GPS      | GPS2   | GPS, Mag                                    |                                   |
| SERIAL5  | USART3 | None     | DEBUG  | Debug                                       | No DMA                            |
| SERIAL6  | UART4  | None     | UART4  | User                                        | Same connector as I2C3            |

- The USART3 connector is labelled DEBUG and also carries the SWD pins, but the UART is available as a general purpose serial port with ArduPilot.
- All UARTs except USART3 are DMA capable.

## RC Input

The RC IN pin is available on both the SBUS RC connector and the SBUS RC row of the output header. It is mapped to a timer input and can be used for all ArduPilot supported unidirectional receiver protocols, such as PPM, S.BUS, DSM, iBUS, SUMD and SRXL. FPort connected to RC IN provides RC only, without telemetry. CRSF/ELRS and SRXL2 need a true bi-directional UART and cannot be used on RC IN.

To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART (see [UART Mapping](#uart-mapping)), such as TELEM1, and set the SERIALn parameters of the UART used:

`SERIALn_PROTOCOL` should be set to `23` (RCIN).

- FPort requires `SERIALn_OPTIONS` be set to `15`.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## PWM Output

The Lectron H7 Matrix has 14 PWM outputs, labelled M1-M14 on the board, which are SERVO1-14 in ArduPilot. M1-M12 are on the main output header, and M13 and M14 are on the top row of the header. Outputs within the same timer group need to use the same output rate and protocol. If any output in a group uses DShot then all outputs in the group need to use DShot.

| Output | SERVO   | Timer group | DShot | Bi-Directional DShot |
| ------ | ------- | ----------- | ----- | -------------------- |
| M1     | SERVO1  | 1 (TIM5)    | Yes   | Yes                  |
| M2     | SERVO2  | 1 (TIM5)    | Yes   | Yes                  |
| M3     | SERVO3  | 1 (TIM5)    | Yes   | Yes                  |
| M4     | SERVO4  | 1 (TIM5)    | Yes   | Yes                  |
| M5     | SERVO5  | 2 (TIM4)    | Yes   | No                   |
| M6     | SERVO6  | 2 (TIM4)    | Yes   | No                   |
| M7     | SERVO7  | 3 (TIM12)   | No    | No                   |
| M8     | SERVO8  | 3 (TIM12)   | No    | No                   |
| M9     | SERVO9  | 4 (TIM1)    | No    | No                   |
| M10    | SERVO10 | 5 (TIM8)    | Yes   | No                   |
| M11    | SERVO11 | 5 (TIM8)    | Yes   | No                   |
| M12    | SERVO12 | 5 (TIM8)    | Yes   | No                   |
| M13    | SERVO13 | 6 (TIM15)   | No    | No                   |
| M14    | SERVO14 | 4 (TIM1)    | No    | No                   |

M9 and M14 share timer group 4.

To enable Bi-Directional DShot on M1-M4 (SERVO1-4), set `SERVO_BLH_MASK` and `SERVO_BLH_BDMASK` to `15` and select a DShot protocol with `SERVO_BLH_OTYPE` (or `MOT_PWM_TYPE` if they are multicopter motors).

## Battery Monitoring

The board is configured by default for an INA238 based I2C power module on the POWER IN connector (I2C1): `BATT_MONITOR` = 21, `BATT_I2C_BUS` = 1, `BATT_I2C_ADDR` = 0 (probe the supported addresses). There is no analog voltage or current sensing input.

Alternatively, a DroneCAN power monitor can be connected to one of the CAN connectors (see [CAN](#can)). The correct battery monitor parameters depend on the power module connected; see `BATT_MONITOR` and related `BATT_*` parameters.

## I2C Bus Mapping

| ArduPilot Bus | I2C  | Connected to                                | Type     |
| ------------- | ---- | ------------------------------------------- | -------- |
| 0             | I2C4 | IST8310                                     | Internal |
| 1             | I2C1 | GPS1 connector, POWER IN connector          | External |
| 2             | I2C2 | BMP581, GPS2 connector, I2C2 connector      | External |
| 3             | I2C3 | AT24C02D EEPROM, UART4 connector            | External |

External compasses are probed on buses 1-3.

## Compass

The Lectron H7 Matrix has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## Ethernet

The board has a 10/100 Mbps Ethernet interface on the ETH connector, using a LAN8742A PHY.

Networking is disabled by default. To use it, set `NET_ENABLE` = 1 and reboot. DHCP is enabled by default; for a static address set `NET_DHCP` = 0 and configure `NET_IPADDR0-3`, `NET_NETMASK`, and `NET_GWADDR0-3`. Then configure a network port, for example MAVLink over UDP:

- `NET_P1_TYPE` = 1 (UDP client)
- `NET_P1_PROTOCOL` = 2 (MAVLink2)
- `NET_P1_IP0-3` = IP address of the GCS or companion computer
- `NET_P1_PORT` = 14550

See [Ethernet/Networking](https://ardupilot.org/copter/docs/common-network.html) for details.

## CAN

The Lectron H7 Matrix has two independent CAN buses. CAN1 is available on both the CAN 1A and CAN 1B connectors, and CAN2 is on the CAN 2 connector.

CAN is disabled by default. To use DroneCAN devices, set `CAN_P1_DRIVER` = 1 (CAN1, on CAN 1A/1B) and/or `CAN_P2_DRIVER` = 1 (CAN2), then reboot. See [DroneCAN Setup](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html) for details.

## GPIOs

The PWM outputs can be used as GPIOs (relays, buttons, RPM etc). To use an output as a GPIO, set its `SERVOx_FUNCTION` to -1. See [GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

The numbering of the GPIOs for PIN variables in ArduPilot is:

- M1 50
- M2 51
- M3 52
- M4 53
- M5 54
- M6 55
- M7 56
- M8 57
- M9 58
- M10 59
- M11 60
- M12 61
- M13 62
- M14 63

## Analog Inputs

There are no externally available analog inputs. The 5 V board supply and the 3.3 V sensor supply are monitored internally. RSSI can be obtained from the receiver over the RC protocol (`RSSI_TYPE` = 3) or from an RC channel (`RSSI_TYPE` = 2).

## Connectors

Unless otherwise noted, all connectors are JST-GH (1.25 mm pitch). Exceptions:

- Output header (M1-M14 and SBUS RC): 2.54 mm pin headers
- USB: Type-C

## Typical Wiring Diagram

![Lectron H7 Matrix wiring diagram](h7-matrix-wiring.png)

## Loading Firmware

Firmware for this board can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-H7-Matrix".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.

## Further Information

- [Lectron H7 Matrix documentation](https://lectronuser.github.io/Lectron-Doc-Center/md/h7-matrix/)
