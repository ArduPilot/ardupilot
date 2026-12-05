# Lectron H7 FPV Flight Controller

![Lectron H7 FPV top and bottom](h7-fpv.png)

The Lectron H7 FPV is a flight controller designed by [Lectron](https://lectrontech.com/) for FPV multirotors. It is based on an STM32H743 processor and has an onboard analog OSD.

## Where to Buy

For pricing and purchasing information, please [contact Lectron](https://lectrontech.com/contact-us/).

## Specifications

- **Processor**
  - STM32H743 32-bit processor, Arm Cortex-M7, 480 MHz, 2 MB flash, 1 MB RAM
- **Sensors**
  - InvenSense ICM-42688-P IMU (accel, gyro), SPI1
  - No onboard barometer or compass
- **Onboard storage**
  - microSD card for logging
  - W25Q128JV 16 MB dataflash (SPI2)
- **OSD**
  - AT7456E analog OSD (SPI2)
- **Power**
  - Input voltage: 4S-12S LiPo on VIN
  - Analog battery voltage and current sensing (VIN and I_BAT on the ESC connector)
  - 5 V, 12 V and 3.3 V outputs
- **Interfaces**
  - 4x UARTs (TELEM1, GPS1, DEBUG, ESC telemetry RX)
  - RC input (timer input)
  - 9x PWM outputs, 6 of them DShot capable and 4 bi-directional DShot capable
  - 2x external I2C buses (SCL1/SDA1 on the GPS1 pads, SCL4/SDA4)
  - Analog camera input and VTX output with onboard OSD
  - USB Type-C
  - Buzzer output
- **Size and Dimensions**
  - Weight: 9 g
  - Dimensions: 35.97 x 35.97 x 7.79 mm
  - Mounting: 30.5 x 30.5 mm hole spacing
  - Operating temperature: -20 to 80 deg C

![Lectron H7 FPV dimensions](h7-fpv-dimension.png)

## Pinout

![Lectron H7 FPV pinout](h7-fpv-pinouts.png)

![Lectron H7 FPV DEBUG and ESC connectors](h7-fpv-connectors.png)

The red pad on each solder pad group marks Pin 1.

See [Connectors](#connectors) for connector types.

## UART Mapping

Default mapping and protocols are shown below.

| Serial # | UART   | Protocol      | Port     | Function            | Notes   |
| -------- | ------ | ------------- | -------- | ------------------- | ------- |
| SERIAL0  | OTG1   | MAVLink2      | USB      | USB                 |         |
| SERIAL1  | UART7  | MAVLink2      | TX7/RX7  | Telemetry port      |         |
| SERIAL2  | USART1 | GPS           | TX1/RX1  | GPS                 |         |
| SERIAL3  | USART3 | None          | DEBUG    | Debug               |         |
| SERIAL4  | USART2 | ESC Telemetry | PWM1     | 4in1 ESC telemetry  | RX only |

All UARTs are DMA capable.

## RC Input

The RC input pad is mapped to a timer input and can be used for all ArduPilot supported unidirectional receiver protocols, such as PPM, S.BUS, DSM, iBUS, SUMD and SRXL. FPort connected to RC input provides RC only, without telemetry. CRSF/ELRS and SRXL2 need a true bi-directional UART and cannot be used on the RC input pad.

To use CRSF, SRXL2, or FPort with telemetry, connect the receiver to a full UART (see [UART Mapping](#uart-mapping)), such as UART7 (TX7/RX7), and set its `SERIALn_PROTOCOL` to `23` (RCIN):

- FPort requires `SERIALn_OPTIONS` be set to `15`.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for details.

## OSD Support

The Lectron H7 FPV has an onboard AT7456E analog OSD (`OSD_TYPE` = 1). Connect the camera video to CAM IN and the VTX video input to CAM TX. Simultaneous DisplayPort OSD is available on any spare UART by setting its `SERIALn_PROTOCOL` to `42` and `OSD_TYPE2` = 5.

## PWM Output

The Lectron H7 FPV has 9 PWM outputs, which are SERVO1-9 in ArduPilot. Outputs 1-4 are FMU_CH1-4 on the PWM1 (ESC) connector, and outputs 5-9 are the PWM5-PWM9 pads. Outputs within the same timer group need to use the same output rate and protocol. If any output in a group uses DShot then all outputs in the group need to use DShot.

| Output   | SERVO  | Timer group | DShot | Bi-Directional DShot |
| -------- | ------ | ----------- | ----- | -------------------- |
| FMU_CH1  | SERVO1 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH2  | SERVO2 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH3  | SERVO3 | 1 (TIM1)    | Yes   | Yes                  |
| FMU_CH4  | SERVO4 | 1 (TIM1)    | Yes   | Yes                  |
| PWM5     | SERVO5 | 2 (TIM4)    | Yes   | No                   |
| PWM6     | SERVO6 | 2 (TIM4)    | Yes   | No                   |
| PWM7     | SERVO7 | 3 (TIM5)    | No    | No                   |
| PWM8     | SERVO8 | 3 (TIM5)    | No    | No                   |
| PWM9     | SERVO9 | 4 (TIM15)   | No    | No                   |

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

| ArduPilot Bus | I2C  | Connected to          | Type     |
| ------------- | ---- | --------------------- | -------- |
| 0             | I2C1 | SCL1/SDA1 pads (GPS1) | External |
| 1             | I2C4 | SCL4/SDA4 pads        | External |

External compasses are probed on both buses.

## Barometer

The Lectron H7 FPV has no onboard barometer. Without a barometer the EKF has no height source at default settings (`EK3_SRC1_POSZ` = 1, Baro); to use GPS altitude set `EK3_SRC1_POSZ` = 3. Altitude-holding modes are not reliable with GPS altitude alone.

An external I2C barometer can be connected to the SCL1/SDA1 or SCL4/SDA4 pads. External barometers are not probed by default: set the bit for its type in `BARO_PROBE_EXT` (for example 2 for BMP280, 8192 for BMP581) and reboot.

## Logging

Logs are written to the microSD card by default. The onboard W25Q128JV dataflash can be used instead, or in addition, by setting `LOG_BACKEND_TYPE` (1 = microSD, 4 = dataflash, 5 = both).

## Compass

The Lectron H7 FPV has no onboard compass. Connect an external I2C compass, usually as part of a GPS/Compass module, to the TX1/RX1 and SCL1/SDA1 pads.

## GPIOs

The PWM outputs can be used as GPIOs (relays, buttons, RPM etc). To use an output as a GPIO, set its `SERVOx_FUNCTION` to -1. See [GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

The numbering of the GPIOs for PIN variables in ArduPilot is:

- FMU_CH1 50
- FMU_CH2 51
- FMU_CH3 52
- FMU_CH4 53
- PWM5 54
- PWM6 55
- PWM7 56
- PWM8 57
- PWM9 58

## Analog Inputs

There are no externally available analog inputs other than the battery voltage and current inputs. The 5 V board supply is monitored internally.

## Connectors

- DEBUG (1): 6-pin connector with USART3 and SWD
- PWM1 (2): 8-pin 4in1 ESC connector with VIN, I_BAT, ESC telemetry RX and FMU_CH1-4
- USB: Type-C
- All other signals are on 2.54 mm solder pads

## Typical Wiring Diagram

![Lectron H7 FPV wiring diagram](h7-fpv-wiring.png)

## Loading Firmware

Firmware for this board can be found at the [ArduPilot firmware server](https://firmware.ardupilot.org) in sub-folders labeled "Lectron-H7-FPV".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.

## Further Information

- [Lectron-Doc-Center](https://lectronuser.github.io/Lectron-Doc-Center/)
