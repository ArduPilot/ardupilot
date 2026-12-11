# Lectron Pi5 Pro Autopilot

![Lectron Pi5 Pro Autopilot](pi5-pro-1.png)

![Lectron Pi5 Pro Autopilot](pi5-pro-2.png)

The Lectron Pi5 Pro Autopilot is an integrated flight control and companion computing platform that combines a Pixhawk FMUv6X compatible flight controller with a Raspberry Pi Compute Module 5 on a single unified board. Designed by [Lectron](https://lectrontech.com/), it maintains a clear separation between safety-critical real-time control and high-level computing workloads.

The FMU follows the Pixhawk FMUv6X open standard with triple-redundant IMUs and dual barometers on separate buses, enabling seamless sensor failover. An independent STM32F103 IO processor handles R/C and PWM outputs in isolation from the main FMU core.

## Where to Buy

Order from [here](https://www.ozdisan.com/p/otopilot-sistemleri-1005816/lectron-pi5-autopilot-1595027)

## Specifications

### Processor

- STM32H753 (32-bit Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM)
- STM32F103 (32-bit Arm Cortex-M3, 72 MHz, 64 KB SRAM)

### Sensors & Onboard Elements

- InvenSense ICM-45686 IMU (accel, gyro) - Lectron IMU-01 sensor board
- Bosch BMI088 IMU (accel, gyro) - Lectron IMU-01 sensor board
- InvenSense ICM-42688-P IMU (accel, gyro) - flight controller board
- TE MS5611 barometer - flight controller board
- Bosch BMP581 barometer - Lectron IMU-01 sensor board
- Bosch BMM350 magnetometer - Lectron IMU-01 sensor board
- FM25V02A 256 Kbit FRAM for parameter storage
- AT24C02D and 24LC64T EEPROMs
- 1W Heater

### Companion Computer

- **Supported module:** Raspberry Pi Compute Module 5 (CM5 / CM5 Lite)
- **Connection:** CM5 board-to-board connector

## Power

- **Power input:** 9-26 VDC (3S-6S LiPo), XT30 connector
- **Overcurrent protection:** 5 A maximum
- **FMU and CM5 shared rail:** 5 V regulated bus
- **5 V peripheral output limit:** 1.5 A total, shared across all FMU and CM5 peripheral 5 V outputs
- **Protection:** reverse polarity, overcurrent
- **Voltage monitoring:** INA238 (I2C)
- **Servo rail sensing limit:** 16 VDC

## Interfaces

### Flight Controller

- RC input (all unidirectional RC protocols)
- microSD card
- 100-Mbps FMU Ethernet
- 2x CAN bus ports
- SPI6 port (2x CS)
- 16x PWM outputs (8x IO & 8x FMU)
- 2x GPS ports (Full GPS & Basic GPS)
- 3x I2C Bus
- 7x UART/USART based ports (TELEM3 is hardwired to the CM5 on the PCB)
- PAB Standard (for V6X) FMU & IO Debug ports
- Type-C USB port

### Companion Computers

- Active cooler (0.75W Fan)
- 2x 22 pin CSI Camera Port
- M.2 Key-M (2230/2242) slot for NVMe SSD or AI accelerator
- 1-Gbps Ethernet (with onboard magnetics)
- 8-position DIP switch for boot mode and peripheral configurations
- 16x GPIO (total), 4x dedicated PWM pin
- 2x I2C buses
- 1x UART bus
- 1x SPI bus  (1x CS)
- 2x USB 3.0 Type-C
- Micro USB 2.0 (CM5 eMMC flashing)

### Other

![dimension](pi5-pro-dimension.png)

- Weight: 162.4 g (with Lectron IMU-01 & CM5 Lite & SD cards, without Hailo M2)
- Dimensions: 118.9 (L) x 67.1 (W) x 30.1 (H) mm
- Operating Temperature: -40 to 70 deg C

## Pinouts

![cm5 view front](pi5-pro-front.png)

![cm5 view back](pi5-pro-back.png)

![pinout](pi5-pro-pinouts.png)

See [Connectors](#connectors) for connector types. USB (Type-C), microSD, CSI-1/CSI-2 (22-pin FFC, 0.5 mm pitch, 4-lane MIPI), M.2 Key-M, micro HDMI, and USB 3.0/2.0 ports use standard pinouts and are not detailed here. CM5 CAN is provided by an MCP2515 controller on SPI1-CS0, independent of the FMU CAN buses.

See the [Lectron Pi5 Pro Autopilot Pinout Reference](https://lectronuser.github.io/Lectron-Doc-Center/md/raspberry/pinout/) for full connector diagrams and FFC pin assignments.

### CM Switch (8-position)

The CM switches are located on the top face next to the GPS2 connector, labeled `CM SWITCH` on the board, and configure the Raspberry Pi CM5.

| # | Function |
| --- | --- |
| 1 | WiFi disable (active low) |
| 2 | Bluetooth disable (active low) |
| 3 | RPi boot (eMMC boot disable) |
| 4 | EEPROM write protect (active low) |
| 5 | Ethernet sync out |
| 6 | USB OTG ID |
| 7 | PMIC enable |
| 8 | Power button |

## Flight Controller UART Mapping

| Serial # | UART   | Protocol | Port      | Function                                 | Notes                                        |
| -------- | ------ | -------- | --------- | ---------------------------------------- | -------------------------------------------- |
| SERIAL0  | OTG1   | MAVLink2 | USB       | OTG                                      | USB Type-C 2.0                               |
| SERIAL1  | UART7  | MAVLink2 | TELEM1    | Telemetry port                           | Hardware flow control                        |
| SERIAL2  | UART5  | MAVLink2 | TELEM2    | Telemetry port                           | Hardware flow control                        |
| SERIAL3  | USART1 | GPS      | GPS1      | GPS, Mag, Buzzer, Safety Switch, LED     | Full GPS port                                |
| SERIAL4  | UART8  | GPS      | GPS2      | GPS, Mag                                 | GPS2                                         |
| SERIAL5  | USART2 | MAVLink2 | TELEM3    | Hardwired to CM5 UART3                   | Hardware flow control; no external connector |
| SERIAL6  | UART4  | None     | UART/I2C  | External / I2C3 shared                   | Shared with I2C3                             |
| SERIAL7  | USART3 | None     | FMU DEBUG | FMU Debug Console                        | FMU(H753) Debug port                         |

- USART6 provides the internal link between the FMU and the STM32F103 IO co-processor (IOMCU).
- All UARTs except SERIAL7 (USART3, FMU DEBUG) are DMA capable. SERIAL7 is configured without DMA.

## RC Input

The PPM/SBUS RC connector (`5V / RC IN / NC / RC OUT / GND`) is wired directly to the STM32F103 IO co-processor. RC IN can be used for all ArduPilot supported unidirectional receiver protocols (PPM, S.BUS, DSM, iBUS, SUMD, SRXL, ST24), and the protocol is auto-detected. FPort connected to RC IN provides RC only, without telemetry, and requires S.BUS output to be disabled (`BRD_SBUS_OUT` = 0). RC OUT provides an S.BUS servo output.

CRSF/ELRS and SRXL2 need a true bi-directional UART. To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART, such as TELEM1 (SERIAL1). CRSF/ELRS needs a UART with DMA for reliable operation; every UART except FMU DEBUG (SERIAL7) has DMA. Below are example setups for the SERIALn parameters of the UART used.

`SERIALn_PROTOCOL` should be set to `23` (RCIN).

- FPort requires `SERIALn_OPTIONS` be set to `15` and connects only the RX pin.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

Any UART can be used for RC system connections in ArduPilot and is compatible with all protocols except PPM. See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## PWM Output

The board has 16 PWM outputs: 8 IO (MAIN) outputs driven by the STM32F103 IO co-processor and 8 FMU (AUX) outputs driven by the STM32H753 FMU.

### I/O PWM - STM32F103

IO outputs support PWM only. DShot is not supported on any IO output. All outputs within the same timer group must use the same protocol and update rate.

| IO Channel | Timer / Channel | DShot |
| ---------- | --------------- | ----- |
| IO_CH 1    | TIM2_CH1        | No    |
| IO_CH 2    | TIM2_CH2        | No    |
| IO_CH 3    | TIM4_CH3        | No    |
| IO_CH 4    | TIM4_CH4        | No    |
| IO_CH 5    | TIM3_CH1        | No    |
| IO_CH 6    | TIM3_CH2        | No    |
| IO_CH 7    | TIM3_CH3        | No    |
| IO_CH 8    | TIM3_CH4        | No    |

### FMU PWM - STM32H753

FMU_CH 1-6 support DShot. FMU_CH 1-4 (SERVO9-12) also support bi-directional DShot. FMU_CH 7-8 do not support DShot (TIM12 has no DMA). All outputs within the same timer group must use the same protocol and update rate.

To enable bi-directional DShot on FMU_CH 1-4 (SERVO9-12), set `SERVO_BLH_MASK` and `SERVO_BLH_BDMASK` to `3840` and select a DShot protocol with `SERVO_BLH_OTYPE` (or `MOT_PWM_TYPE` if they are multicopter motors).

| FMU Channel | Timer / Channel | DShot | Bi-dir DShot |
| ----------- | --------------- | ----- | ------------ |
| FMU_CH 1    | TIM5_CH4        | Yes   | Yes          |
| FMU_CH 2    | TIM5_CH3        | Yes   | Yes          |
| FMU_CH 3    | TIM5_CH2        | Yes   | Yes          |
| FMU_CH 4    | TIM5_CH1        | Yes   | Yes          |
| FMU_CH 5    | TIM4_CH2        | Yes   | No           |
| FMU_CH 6    | TIM4_CH3        | Yes   | No           |
| FMU_CH 7    | TIM12_CH1       | No    | No           |
| FMU_CH 8    | TIM12_CH2       | No    | No           |

The FMU DEBUG connector has a pin labeled PH11. This is the same signal as the FMU_CH 3 output.

## Battery Monitoring

The board defaults to an onboard INA238 I2C voltage sensor on I2C1, which measures the PWR IN (3S-6S) supply. It provides voltage sensing only; it has no shunt for current sensing.

The PWR IN voltage is also measured onboard through a 16.4:1 voltage divider on analog pin 12. The divider is already applied in the firmware, so it can be used as an analog voltage-only monitor with `BATTn_MONITOR` = 3, `BATTn_VOLT_PIN` = 12 and `BATTn_VOLT_MULT` = 1. There is no analog current sensing input.

An external I2C-compatible power module providing both voltage and current sensing can be connected via the PWR I2C port (I2C2).

Alternatively, a DroneCAN power monitor or smart battery can be connected via one of the CAN ports (see [CAN](#can)) for voltage and current sensing over CAN. The correct battery monitor parameters depend on the power module connected; see `BATT_MONITOR` and related `BATT_*` parameters.

## I2C Bus Mapping

| ArduPilot Bus | I2C  | Connected to                                               | Type     |
| ------------- | ---- | ---------------------------------------------------------- | -------- |
| 0             | I2C4 | BMP581, BMM350 (IMU-01 sensor board), 24LC64T EEPROM       | Internal |
| 1             | I2C1 | INA238 (onboard), GPS1 connector                           | External |
| 2             | I2C2 | MS5611 (onboard), PWR I2C connector, GPS2 connector, I2C connector | External |
| 3             | I2C3 | AT24C02D EEPROM, UART/I2C connector (shared)               | External |

External compasses are probed on buses 1-3.

## Compass

There is no compass on the flight controller board itself. A BMM350 I2C magnetometer is provided on the Lectron IMU-01 sensor board bundled with the Lectron Pi5 Pro Autopilot. The IMU-01 board mounts on the flight controller in a single fixed position and orientation, so the compass orientation is preset in firmware and no user change is required.

## IMU Heater

The Lectron IMU-01 sensor board has two built-in 51 Ohm heater resistors, driven by the flight controller's heater output, providing about 1 W of heating in total.
The target temperature is set with the `BRD_HEAT_TARG` parameter, in degrees C (default 45).

## GPIOs

The PWM outputs and some other pins can be used as GPIOs (relays, buttons, RPM etc).

The numbering of the GPIOs for PIN variables in ArduPilot is:

- FMU_CH_1 50
- FMU_CH_2 51
- FMU_CH_3 52
- FMU_CH_4 53
- FMU_CH_5 54
- FMU_CH_6 55
- FMU_CH_7 56
- FMU_CH_8 57
- NFC_GPIO 59
- SPI NRST 70 (SPI connector)
- SPI SYNC 71 (SPI connector)
- IO_CH_1 101
- IO_CH_2 102
- IO_CH_3 103
- IO_CH_4 104
- IO_CH_5 105
- IO_CH_6 106
- IO_CH_7 107
- IO_CH_8 108

## Analog Inputs

There are no externally available analog inputs. The PWR IN voltage is monitored onboard on analog pin 12 (see [Battery Monitoring](#battery-monitoring)). RSSI can be obtained from the receiver over the RC protocol (`RSSI_TYPE` = 3) or from an RC channel (`RSSI_TYPE` = 2).

## Connectors

Unless otherwise noted, all FMU-side and CM5-side connectors are JST-GH (1.25 mm pitch). Exceptions:

- PWR IN: XT30
- FMU DEBUG and IO DEBUG (PAB standard): JST-SH
- CM FAN: JST-SH

## CAN

The flight controller has two independent CAN buses: CAN1 on the `CAN 1` connector and CAN2 on the `CAN 2` connector. The `CM CAN` connector belongs to the CM5 and is not connected to the flight controller.

CAN is disabled by default. To use DroneCAN devices, set `CAN_P1_DRIVER` = 1 (CAN1) and/or `CAN_P2_DRIVER` = 1 (CAN2), then reboot. See [DroneCAN Setup](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html) for details.

## Ethernet

The FMU Ethernet port (100 Mbps, labeled `PX4 ETH`) and the CM5 Ethernet port (1 Gbps, labeled `CM ETH`) are independent and are not connected to each other on the board.

FMU networking is disabled by default. To use it, set `NET_ENABLE` = 1 and reboot. DHCP is enabled by default; for a static address set `NET_DHCP` = 0 and configure `NET_IPADDR0-3`, `NET_NETMASK`, and `NET_GWADDR0-3`. Then configure a network port, for example MAVLink over UDP:

- `NET_P1_TYPE` = 1 (UDP client)
- `NET_P1_PROTOCOL` = 2 (MAVLink2)
- `NET_P1_IP0-3` = IP address of the GCS or companion computer
- `NET_P1_PORT` = 14550

Then reboot. The network address and port settings are only applied at startup.

See [ArduPilot Ethernet/Networking](https://ardupilot.org/copter/docs/common-network.html) for details.

## Typical Wiring Diagram

Pin 1 of each port is marked in red.

![wiring diagram](pi5-pro-wiring.png)

## Loading Firmware

Firmware for these boards can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-Pi5-Pro".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.

### Reflashing the bootloader over SWD (advanced)

This is only needed to restore a corrupted bootloader or to switch the
board to a different autopilot ecosystem (e.g. PX4). It requires an SWD
probe and STM32CubeProgrammer, connected to the FMU debug port's
SWDIO/SWDCLK/GND/NRST pins:

1. Connect to the STM32H753 over SWD and let STM32CubeProgrammer detect the chip.
2. Perform a full chip erase, then program the vehicle's `*_with_bl.hex` file
   from the firmware server. The hex file carries its own load addresses, so
   no address needs to be entered.

Once the bootloader is in place, subsequent updates can again be loaded as
`*.apj` files through a GCS.

For full step-by-step instructions and screenshots, see the [Lectron FMU Firmware Installation guide](https://lectronuser.github.io/Lectron-Doc-Center/md/raspberry/setup/#fmu-firmware-installation).

## Assembly

For the assembly and installation guide, follow this section: the [Lectron Pi5 Assembly Guide](https://lectronuser.github.io/Lectron-Doc-Center/md/raspberry/assembly/).

## Further Information

- [Lectron-Doc-Center](https://lectronuser.github.io/Lectron-Doc-Center/md/raspberry/)
