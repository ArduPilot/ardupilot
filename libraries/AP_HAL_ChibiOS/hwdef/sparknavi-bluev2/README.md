# SparkNavi Blue2

The SparkNavi Blue2 autopilot is manufactured by [SparkNavi](https://www.sparknavi.com)

![SparkNavi Blue2](sparknavi-bluev2.png)

## Where to Buy

[SparkNavi Blue2 product page](https://www.sparknavi.com/flight-controller/sparknavi-blue/)

## Specifications

- Processor

  - STM32H743 32-bit processor, 480MHz
  - STM32F103 IOMCU
  - 2MB Flash
  - 1MB RAM

- Sensors

  - InvenSense ICM-42688-P IMU
  - InvenSense IIM-42652 IMU (early hardware revisions) or Bosch BMI270 IMU (later hardware revisions)
  - Bosch BMP581 Barometer (early hardware revisions) or TE MS5611 Barometer (later hardware revisions)
  - iSentek IST8310 Magnetometer

- Interfaces

  - Micro SD card
  - USB-C
  - 14 PWM outputs (8 Main + 6 AUX)
  - 5 UARTs, two with flow control
  - Dual CAN
  - I2C expansion port
  - SPI expansion port
  - ADC expansion port (6.6V input range)
  - FRAM for parameter storage
  - Safety switch input (on GPS1 connector)

- Power

  - Dual power input connectors (POWER1, POWER2) with independent voltage and current monitoring

- Dimensions

  - Size: 73.3 × 47.4 × 17 mm
  - Weight: 70g with MicroSD card

![SparkNavi Blue2 Dimensions](sparknavi-bluev2-dimensions.png)

All hardware revisions use the same firmware. The fitted IMU and barometer are detected automatically at boot.

## Pinout

![SparkNavi Blue2 Pinout](sparknavi-bluev2-pinout.png)

## UART Mapping

| Port | UART   | Protocol | TX DMA | RX DMA | Notes                       |
|------|--------|----------|--------|--------|-----------------------------|
| 0    | USB    | MAVLink2 | ✘      | ✘      |                             |
| 1    | USART2 | MAVLink2 | ✔      | ✔      | TELEM1, CTS/RTS             |
| 2    | USART3 | MAVLink2 | ✔      | ✔      | TELEM2, CTS/RTS             |
| 3    | USART1 | GPS      | ✘      | ✘      | GPS1                        |
| 4    | UART4  | GPS      | ✘      | ✘      | GPS2                        |
| 5    | UART7  | None     | ✘      | ✘      | Debug, on SBUSo connector   |
| 6    | USB    | SLCAN    | ✘      | ✘      | USB2                        |

USART2 (TELEM1) and USART3 (TELEM2) have CTS/RTS flow control pins.

UART7 (SERIAL5) is only available on the SBUSo connector. It has no protocol set by default; set `SERIAL5_PROTOCOL` to use it.

## SBUSo Connector

The SBUSo connector is a 2x3 pin header next to the POWER2 connector. It carries UART7 TX and RX (SERIAL5), the shared SBUS Out/RSSI In pin, VDD_SERVO and GND.

## RC input

RC input is configured on the RC IN/SBUS IN pin on the MAIN OUT connector. This pin supports all unidirectional RC protocols (PPM, SBUS, iBus, DSM, DSM2, DSM-X, SRXL, and SUMD).

The SPKT connector provides a 3.3V output, GND, and a shared SBUS_OUT/RSSI_IN pin. It does not carry a dedicated DSM data pin or software power control.

For CRSF/ELRS, SRXL2, and bidirectional FPort with telemetry, a full UART such as SERIAL2 (USART3/TELEM2) must be used. Below are setups using SERIAL2.

- `SERIAL2_PROTOCOL` should be set to "23".
- FPort would require `SERIAL2_OPTIONS` be set to "15". This value includes pin swap, so the single FPort wire connects to the TELEM2 RX pin.
- CRSF/ELRS would require `SERIAL2_OPTIONS` be set to "0".
- SRXL2 would require `SERIAL2_OPTIONS` be set to "4" and connects only the TX pin.

Any UART can be used for RC system connections in ArduPilot also, and is compatible with all protocols except PPM. See [RC systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for details.

## PWM Outputs

The SparkNavi Blue2 supports up to 14 PWM outputs.

First 8 outputs (labelled PWM 1 to PWM 8) are controlled by a dedicated STM32F103 IO controller. The remaining 6 outputs (labelled AUX 1 to AUX 6) are the "auxiliary" outputs. These are directly attached to the STM32H743 FMU controller.

All 14 outputs support normal PWM and DShot output formats. DShot on the MAIN OUT outputs (IO controller) requires [BRD_IO_DSHOT](https://ardupilot.org/copter/docs/parameters.html#brd-io-dshot-load-dshot-fw-on-io) to be set to 1, followed by a reboot, which loads the DShot firmware onto the IO controller. Doing so disables PPM, DSM, iBus, SUMD, SRXL and ST24 input on the IO controller's RC input pin. SBUS and FPort on that pin continue to work. PWM Outputs AUX 1 to AUX 6 support Bi-Directional DShot.

The 8 IO PWM outputs are in 3 groups:

- Outputs 1 and 2 in group1
- Outputs 3 and 4 in group2
- Outputs 5, 6, 7 and 8 in group3

The 6 FMU PWM outputs are in 3 groups:

- Outputs 9, 10, 11 and 12 in group1
- Output 13 in group2
- Output 14 in group3

Channels within the same group need to use the same output rate. If any channel in a group uses DShot then all channels in the group need to use DShot.

## CAN

The CAN 1 and CAN 2 connectors support DroneCAN peripherals. DroneCAN is enabled on both by default.

## SPI Connector

The SPI connector is wired to SPI6. The standard firmware has no device configured on this bus, so nothing connected to it will work without a custom firmware build.

## Compass

The SparkNavi Blue2 has a built-in IST8310 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

External I2C devices connect to the I2C, GPS1 or GPS2 connectors, which share one bus. Early hardware revisions have no on-board pull-up resistors on this bus and rely on the weak internal pull-ups of the processor, so connected devices should have their own pull-up resistors (most GPS/compass modules do). Later hardware revisions add on-board pull-up resistors.

## RSSI

Analog RSSI is read on the RSSI IN pin of the MAIN OUT connector. The same signal is shared with SBUS Out and is also present on the SBUSo and SPKT connectors, so analog RSSI input and SBUS output cannot be used at the same time.

If the RSSI pin is used for analog RSSI input, set `RSSI_ANA_PIN` to 103 and `RSSI_TYPE` to "1".

If instead the RC protocol provides RSSI data, set `RSSI_TYPE` to "3" and no pin is needed.

## Analog Airspeed

The ADC connector provides one general purpose analog input, labelled ADC1_6.6V, which accepts up to 6.6V. If an analog airspeed sensor is connected to this pin, set `ARSPD_PIN` to 18 and `ARSPD_TYPE` to "2".

## GPIOs

The board labels and the corresponding ArduPilot output numbers are shown below.

| Pin            | GPIO Number |
|----------------|-------------|
| AUX1 (PWM9)    | 50          |
| AUX2 (PWM10)   | 51          |
| AUX3 (PWM11)   | 52          |
| AUX4 (PWM12)   | 53          |
| AUX5 (PWM13)   | 54          |
| AUX6 (PWM14)   | 55          |
| CAN1_SILENT    | 70          |
| CAN2_SILENT    | 71          |
| ALARM          | 77          |
| PWM1 (MAIN1)   | 101         |
| PWM2 (MAIN2)   | 102         |
| PWM3 (MAIN3)   | 103         |
| PWM4 (MAIN4)   | 104         |
| PWM5 (MAIN5)   | 105         |
| PWM6 (MAIN6)   | 106         |
| PWM7 (MAIN7)   | 107         |
| PWM8 (MAIN8)   | 108         |

## LED Indicators

Two RGB LEDs are visible through the light pipes labelled EVENT and SYS next to the CAN 1 connector. SYS is driven by the autopilot and EVENT by the IO controller.

| LED   | Colour              | Function                                                           |
|-------|---------------------|--------------------------------------------------------------------|
| SYS   | Red, green and blue | ArduPilot notification LED                                         |
| EVENT | Red                 | On when the IO controller is not receiving data from the autopilot |
| EVENT | Green               | On while the IO controller firmware is running                     |
| EVENT | Blue                | IO controller heartbeat                                            |

SYS shows the standard ArduPilot notification colours, for example alternating red and blue while initialising, double-flashing yellow while pre-arm checks are failing, flashing blue (no GPS lock) or green (GPS lock) when disarmed, and solid blue or green when armed. See [LEDs Meaning](https://ardupilot.org/copter/docs/common-leds-pixhawk.html) for the full list.

In normal operation EVENT alternates between blue and green as the heartbeat blinks. Red is only lit while the IO controller has no data from the autopilot, for example while the autopilot is starting up.

## Battery Monitoring

The board has two analog power monitor inputs. The POWER1 connector feeds the first battery monitor (BATT) and the POWER2 connector feeds the second battery monitor (BATT2). Each connector supplies the autopilot with regulated 5.3V from the power module (6V maximum) and carries the power module's analog voltage and current sense signals.

With the default voltage scaling the battery voltage sense range is up to approximately 55V, which covers batteries up to 12S. The usable range also depends on the rating of the power module.

The default battery parameters are:

- BATT_MONITOR = 4
- BATT_VOLT_PIN = 16
- BATT_CURR_PIN = 17
- BATT_VOLT_MULT = 16.76
- BATT_AMP_PERVLT = 100

A second battery monitor is also enabled by default:

- BATT2_MONITOR = 4
- BATT2_VOLT_PIN = 14
- BATT2_CURR_PIN = 15
- BATT2_VOLT_MULT = 16.76
- BATT2_AMP_PERVLT = 100

These scale values are calibrated for the SparkNavi Blue2 power module and may need adjustment for other power modules.

## Networking

PPP networking support is included in the firmware for this board. This allows the autopilot to join an Ethernet network through a PPP to Ethernet adapter connected to a UART. TELEM1 or TELEM2 is recommended as these ports have flow control. For example, using TELEM2:

- `NET_ENABLE` = 1
- `SERIAL2_PROTOCOL` = 48 (PPP)
- `SERIAL2_BAUD` = the rate used by the adapter (12500000 is typical with flow control)

Reboot the autopilot after changing these parameters. See [Ethernet / Network Setup](https://ardupilot.org/plane/docs/common-network.html) for details.

## Firmware

Firmware for the SparkNavi Blue2 is available from [ArduPilot Firmware Server](https://firmware.ardupilot.org) under the `sparknavi-bluev2` target.

## Loading Firmware

The SparkNavi Blue2 has a preloaded ArduPilot bootloader, which allows the user to use a compatible ground station software to upload the `.apj` file.
