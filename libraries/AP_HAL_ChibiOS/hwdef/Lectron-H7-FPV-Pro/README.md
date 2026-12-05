# Lectron H7 FPV Pro Flight Controller

![Lectron H7 FPV Pro](h7-fpv-pro.png)

The Lectron H7 FPV Pro is a flight controller designed by [Lectron](https://lectrontech.com/) for FPV multirotors. It is based on an STM32H743 processor and has an onboard analog OSD, a barometer and a CAN bus.

## Where to Buy

For pricing and purchasing information, please [contact Lectron](https://lectrontech.com/contact-us/).

## Specifications

- **Processor**
  - STM32H743 32-bit processor, Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM
- **Sensors**
  - InvenSense ICM-42688-P IMU (accel, gyro), SPI1
  - Bosch BMP581 barometer, I2C2
  - iSentek IST8310 magnetometer, I2C4
- **Onboard storage**
  - microSD card for logging
- **OSD**
  - AT7456E analog OSD (SPI2)
- **Power**
  - Input voltage: 4S-12S LiPo on VIN
  - Analog battery voltage and current sensing (VIN and I_BAT on the PWM1 connector)
  - 12 V output on the POWER and VIDEO IN connectors, 5 V output on the other connectors
- **Interfaces**
  - 4x UARTs (TELEM1 with RTS/CTS, GPS1, DEBUG, ESC telemetry RX)
  - RC input (timer input) on the SBUS IN connector
  - 9x PWM outputs, 6 of them DShot capable and 4 bi-directional DShot capable
  - 1x CAN bus
  - 1x external I2C bus (GPS connector)
  - Analog camera input (VIDEO IN) and VTX output (VIDEO OUT) with onboard OSD
  - USB Type-C
  - Buzzer pads (BUZZER+ / BUZZER-)
- **Size and Dimensions**
  - Weight: 9 g
  - Dimensions: 35.97 x 35.97 x 8.94 mm
  - Mounting: 30.5 x 30.5 mm hole spacing
  - Operating temperature: -25 to 85 deg C

![Lectron H7 FPV Pro dimensions](h7-fpv-pro-dimension.png)

## Pinout

![Lectron H7 FPV Pro connectors](h7-fpv-pro-connectors.png)

See [Connectors](#connectors) for connector types.

## UART Mapping

Default mapping and protocols are shown below.

| Serial # | UART   | Protocol      | Port     | Function            | Notes                 |
| -------- | ------ | ------------- | -------- | ------------------- | --------------------- |
| SERIAL0  | OTG1   | MAVLink2      | USB      | USB                 |                       |
| SERIAL1  | UART7  | MAVLink2      | TELEM1   | Telemetry port      | Hardware flow control |
| SERIAL2  | USART1 | GPS           | GPS      | GPS                 |                       |
| SERIAL3  | USART3 | None          | DEBUG    | Debug               |                       |
| SERIAL4  | USART2 | ESC Telemetry | PWM1     | 4in1 ESC telemetry  | RX only               |

All UARTs are DMA capable.

## RC Input

The RC IN pin of the SBUS IN connector is mapped to a timer input and can be used for all ArduPilot supported unidirectional receiver protocols, such as PPM, S.BUS, DSM, iBUS, SUMD and SRXL. FPort connected to RC IN provides RC only, without telemetry. CRSF/ELRS and SRXL2 need a true bi-directional UART and cannot be used on RC IN.

To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART (see [UART Mapping](#uart-mapping)), such as TELEM1, and set its `SERIALn_PROTOCOL` to `23` (RCIN):

- FPort requires `SERIALn_OPTIONS` be set to `15`.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## OSD Support

The Lectron H7 FPV Pro has an onboard AT7456E analog OSD (`OSD_TYPE` = 1). Connect the camera to VIDEO IN and the VTX to VIDEO OUT. Simultaneous DisplayPort OSD is available on any spare UART by setting its `SERIALn_PROTOCOL` to `42` and `OSD_TYPE2` = 5.

## PWM Output

The Lectron H7 FPV Pro has 9 PWM outputs, which are SERVO1-9 in ArduPilot. FMU_CH1-4 are on the PWM1 (ESC) connector and FMU_CH5-9 are on the PWM2 OUT connector. Outputs within the same timer group need to use the same output rate and protocol. If any output in a group uses DShot then all outputs in the group need to use DShot.

| Output  | SERVO  | Timer group | DShot | Bi-Directional DShot |
| ------- | ------ | ----------- | ----- | -------------------- |
| FMU_CH1 | SERVO1 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH2 | SERVO2 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH3 | SERVO3 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH4 | SERVO4 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH5 | SERVO5 | 2 (TIM4)    | Yes   | No                   |
| FMU_CH6 | SERVO6 | 2 (TIM4)    | Yes   | No                   |
| FMU_CH7 | SERVO7 | 3 (TIM5)    | No    | No                   |
| FMU_CH8 | SERVO8 | 3 (TIM5)    | No    | No                   |
| FMU_CH9 | SERVO9 | 4 (TIM15)   | No    | No                   |

To enable Bi-Directional DShot on FMU_CH1-4 (SERVO1-4), set `SERVO_BLH_MASK` and `SERVO_BLH_BDMASK` to `15` and select a DShot protocol with `SERVO_BLH_OTYPE` (or `MOT_PWM_TYPE` if they are multicopter motors).

## Battery Monitoring

The board has analog battery voltage and current sensing on the VIN and I_BAT pins of the PWM1 (ESC) connector. The default battery monitor parameters are:

- `BATT_MONITOR` = 4
- `BATT_VOLT_PIN` = 8
- `BATT_CURR_PIN` = 4
- `BATT_VOLT_MULT` = 16.4
- `BATT_AMP_PERVLT` = 40.0

These values depend on the ESC or power module used and may need to be adjusted.

## I2C Bus Mapping

| ArduPilot Bus | I2C  | Connected to           | Type     |
| ------------- | ---- | ---------------------- | -------- |
| 0             | I2C4 | IST8310                | Internal |
| 1             | I2C1 | GPS connector SCL/SDA  | External |
| 2             | I2C2 | BMP581                 | Internal |

External compasses are probed on bus 1.

## Compass

The Lectron H7 FPV Pro has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external compass, either as part of an I2C GPS/Compass module on the GPS connector or as a DroneCAN device on the CAN connector.

## CAN

The Lectron H7 FPV Pro has one CAN bus (CAN1) for DroneCAN peripherals such as GPS, compass and power monitors. CAN is disabled by default. To use DroneCAN devices, set `CAN_P1_DRIVER` = 1 and reboot. See [DroneCAN Setup](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html) for details.

## GPIOs

The PWM outputs can be used as GPIOs (relays, buttons, RPM etc). To use an output as a GPIO, set its `SERVOx_FUNCTION` to -1. See [GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

The numbering of the GPIOs for PIN variables in ArduPilot is:

- FMU_CH1 50
- FMU_CH2 51
- FMU_CH3 52
- FMU_CH4 53
- FMU_CH5 54
- FMU_CH6 55
- FMU_CH7 56
- FMU_CH8 57
- FMU_CH9 58

## Analog Inputs

There are no externally available analog inputs other than the battery voltage and current inputs. The 5 V board supply is monitored internally.

## Connectors

| # | Connector | Pins |
| - | --------- | ---- |
| 1 | CAN       | 5V, CAN-H, CAN-L, GND |
| 2 | PWM2 OUT  | FMU_CH5-9, GND |
| 3 | SBUS IN   | 5V, RC IN, GND |
| 4 | TELEM1    | 5V, TX, RX, CTS, RTS, GND |
| 5 | GPS       | 5V, TX, RX, SCL, SDA, GND |
| 6 | POWER     | 12V, VIN, GND |
| 7 | PWM1      | VIN, I_BAT, RX (ESC telemetry), FMU_CH1-4, GND |
| 8 | VIDEO IN  | 12V, GND, VIDEO IN |
| 9 | VIDEO OUT | 5V, GND, VIDEO OUT |
| 10 | DEBUG    | 3V3, TX, RX, SWDIO, SWCLK, GND |

## Loading Firmware

Firmware for this board can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-H7-FPV-Pro".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.

## Further Information

- [Lectron-Doc-Center](https://lectronuser.github.io/Lectron-Doc-Center/)
