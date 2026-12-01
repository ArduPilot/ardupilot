# Lectron Pi5 Autopilot

![Lectron Pi5 Autopilot top](pi5-front.png)

![Lectron Pi5 Autopilot bottom](pi5-back.png)

The Lectron Pi5 Autopilot is an integrated flight control and companion computing platform that combines an STM32H753 flight controller with a Raspberry Pi Compute Module 5 on a single board. Designed by [Lectron](https://lectrontech.com/), it keeps the real-time flight control and the companion computer workloads on separate processors.

## Where to Buy

For pricing and purchasing information, please [contact Lectron](https://lectrontech.com/contact-us/).

## Specifications

### Processor

- STM32H753 (32-bit Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM)

### Sensors & Onboard Elements

- InvenSense ICM-45686 IMU (accel, gyro)
- InvenSense ICM-42688-P IMU (accel, gyro)
- Bosch BMP581 barometer
- iSentek IST8310 magnetometer
- FM25V02A 256 Kbit FRAM for parameter storage
- AT24C02D EEPROM

### Companion Computer

- **Supported module:** Raspberry Pi Compute Module 5 (CM5 / CM5 Lite)
- **Connection:** CM5 board-to-board connector

## Power

- **Power input:** 4S-8S LiPo on the POWER IN connector (XT30)
- **Voltage and current monitoring:** onboard voltage sensing of the POWER IN input, current from the 4-in-1 ESC current sensor (CURR IN on FMU PWM 1)

## Interfaces

### Flight Controller Interfaces

- RC input (all unidirectional RC protocols)
- microSD card
- 1x CAN bus port
- 9x PWM outputs (PWM1 (ESC) and PWM2 connectors)
- 2x GPS ports (Full GPS & Basic GPS)
- 3x external I2C buses
- 7x UART/USART based ports (TELEM3 is hardwired to the CM5 on the PCB)
- FMU Debug port
- Type-C USB port

### Companion Computer Interfaces

- 2x 22 pin CSI camera ports
- M.2 Key-M slot (CM5 PCIe)
- 2x Ethernet ports
- CM5 fan connector
- microSD card slot (for CM5 Lite)

### Other

![dimension](pi5-dimension.png)

- Weight: 38 g
- Dimensions: 59.97 x 57.97 x 10.95 mm
- Mounting: 4x holes, 54.40 x 52.50 mm hole spacing
- Operating Temperature: -20 to 80 deg C

## Pinouts

![Lectron Pi5 connectors](pi5-pinouts.png)

![Lectron Pi5 connector pin assignments](pi5-connectors.png)

See [Connectors](#connectors) for connector types.

## Flight Controller UART Mapping

| Serial # | UART   | Protocol | Port      | Function                             | Notes                                        |
| -------- | ------ | -------- | --------- | ------------------------------------ | -------------------------------------------- |
| SERIAL0  | OTG1   | MAVLink2 | USB       | OTG                                  | USB Type-C                                   |
| SERIAL1  | UART7  | MAVLink2 | TELEM1    | Telemetry port                       | Hardware flow control                        |
| SERIAL2  | UART5  | MAVLink2 | TELEM2    | Telemetry port                       | Hardware flow control                        |
| SERIAL3  | USART1 | GPS      | GPS1      | GPS, Mag, Buzzer, Safety Switch, LED | Full GPS port                                |
| SERIAL4  | UART8  | GPS      | GPS2      | GPS, Mag                             | GPS2                                         |
| SERIAL5  | USART2 | MAVLink2 | TELEM3    | Hardwired to the CM5                 | Hardware flow control; no external connector |
| SERIAL6  | UART4  | None     | UART4/I2C | External / I2C3 shared               | Shared with I2C3                             |
| SERIAL7  | USART3 | None     | FMU DEBUG | FMU Debug Console                    | No DMA                                       |

- SERIAL5 (TELEM3) defaults to MAVLink2 at 921600 baud for the CM5 link.
- All UARTs except SERIAL7 (USART3, FMU DEBUG) are DMA capable.

## RC Input

The RC IN pin is mapped to a timer input and can be used for all ArduPilot supported unidirectional receiver protocols, such as PPM, S.BUS, DSM, iBUS, SUMD and SRXL. FPort connected to RC IN provides RC only, without telemetry. CRSF/ELRS and SRXL2 need a true bi-directional UART and cannot be used on RC IN.

To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART, such as TELEM1 (SERIAL1), and set the SERIALn parameters of the UART used. CRSF/ELRS needs a UART with DMA for reliable operation; every UART except FMU DEBUG (SERIAL7) has DMA.

`SERIALn_PROTOCOL` should be set to `23` (RCIN).

- FPort requires `SERIALn_OPTIONS` be set to `15` and connects only the RX pin.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## PWM Output

The Lectron Pi5 has 9 PWM outputs, which are SERVO1-9 in ArduPilot. M1-M4 (FMU CH1-CH4) are on the FMU PWM 1 (ESC) connector, together with VIN and CURR IN for a 4-in-1 ESC. M5-M9 (FMU CH5-CH9) are on the FMU PWM 2 connector. Outputs within the same timer group need to use the same output rate and protocol. If any output in a group uses DShot then all outputs in the group need to use DShot.

| Output | Timer / Channel | DShot | Bi-dir DShot |
| ------ | --------------- | ----- | ------------ |
| M1     | TIM5_CH4        | Yes   | Yes          |
| M2     | TIM5_CH3        | Yes   | Yes          |
| M3     | TIM5_CH2        | Yes   | Yes          |
| M4     | TIM5_CH1        | Yes   | Yes          |
| M5     | TIM4_CH2        | Yes   | No           |
| M6     | TIM4_CH3        | Yes   | No           |
| M7     | TIM12_CH1       | No    | No           |
| M8     | TIM12_CH2       | No    | No           |
| M9     | TIM1_CH1        | Yes   | No           |

To enable Bi-Directional DShot on M1-M4 (SERVO1-4), set `SERVO_BLH_MASK` and `SERVO_BLH_BDMASK` to `15` and select a DShot protocol with `SERVO_BLH_OTYPE` (or `MOT_PWM_TYPE` if they are multicopter motors).

## Safety Switch

The GPS1 connector has a safety switch input. The safety switch is disabled by default (`BRD_SAFETY_DEFLT` = 0), so the board starts with safety off and outputs enabled. To start in the safe state at boot, set `BRD_SAFETY_DEFLT` = 1 and reboot.

## Battery Monitoring

The board measures the battery voltage on the POWER IN (XT30) input through an onboard 154 kOhm / 10 kOhm divider (scale 16.4). The battery current is read from the current sensor output of a 4-in-1 ESC, connected to the CURR IN pin of the FMU PWM 1 (ESC) connector. The default battery monitor parameters are:

- `BATT_MONITOR` = 4
- `BATT_VOLT_PIN` = 12
- `BATT_CURR_PIN` = 13
- `BATT_VOLT_MULT` = 16.4
- `BATT_AMP_PERVLT` = 40.0

`BATT_VOLT_MULT` matches the onboard divider and normally does not need to be changed. `BATT_AMP_PERVLT` depends on the ESC's current sensor and should be set to the value given by the ESC manufacturer.

## I2C Bus Mapping

| ArduPilot Bus | I2C  | Connected to                              | Type     |
| ------------- | ---- | ----------------------------------------- | -------- |
| 0             | I2C4 | IST8310                                   | Internal |
| 1             | I2C1 | GPS1 connector                            | External |
| 2             | I2C2 | BMP581, GPS2 connector, I2C2 connector    | External |
| 3             | I2C3 | AT24C02D EEPROM, UART4 & I2C connector    | External |

External compasses are probed on buses 1-3.

## Compass

The Lectron Pi5 has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## CAN

The Lectron Pi5 has one CAN bus (CAN1) on the CANBUS connector. CAN is disabled by default. To use DroneCAN devices, set `CAN_P1_DRIVER` = 1 and reboot. See [DroneCAN Setup](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html) for details.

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

## Analog Inputs

There are no externally available analog inputs other than the ESC current input (CURR IN). The 5 V board supply and the 3.3 V sensor supplies are monitored internally. RSSI can be obtained from the receiver over the RC protocol (`RSSI_TYPE` = 3) or from an RC channel (`RSSI_TYPE` = 2).

## Connectors

Unless otherwise noted, all connectors are JST-GH (1.25 mm pitch). Exceptions:

- POWER IN: XT30
- USB: Type-C
- CSI CAM 1/2: 22-pin FFC
- FMU DEBUG: JST-SH (1.0 mm pitch)
- CM5 FAN: JST-SH (1.0 mm pitch)

## Typical Wiring Diagram

![Lectron Pi5 wiring diagram](pi5-wiring.png)

## Loading Firmware

Firmware for this board can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-Pi5".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.

## Further Information

- [Lectron-Doc-Center](https://lectronuser.github.io/Lectron-Doc-Center/)
