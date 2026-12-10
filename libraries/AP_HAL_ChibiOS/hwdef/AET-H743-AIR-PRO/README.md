# AET-H743-AIR-PRO Flight Controller

The AET-H743-AIR-PRO is a flight controller designed and produced by AeroEggTech, based on the STM32H743 microcontroller.

## Features

- STM32H743 (480MHz) microcontroller
- Dual IMUs: ICM-45686 + BMI270 (SPI)
- AT7456E OSD
- 11 PWM / DShot outputs (one dedicated to WS2812 LED)
- 5 UARTs (USART1, USART2, USART3, UART4, UART5) + USB
- 1 CAN bus
- USB-C (virtual COM port)
- SPA06-003 barometer (SPL06 / DPS310 driver, I2C2)
- Onboard SD NAND (CSNP1GCR01-BOW, 128MB) for log storage
- 2 I2C buses
- Dual analog camera inputs with switch
- RGB status LED and WS2812 on PWM11
- Beeper
- Modular solder-free power board option

## Where to Buy

You can purchase the AET-H743-AIR-PRO from the [AeroEggTech Official Store](https://www.aeroeggtech.com/).

## Mechanical

- Dimensions: 55 x 33 x 21 mm
- Weight: 48g

## Pinout

![AET-H743-AIR-PRO overall](AET-H743-AIR-PRO_overall_preview.png)

![AET-H743-AIR-PRO top](AET-H743-AIR-PRO_pin_top.png)

![AET-H743-AIR-PRO side](AET-H743-AIR-PRO_pin_side.png)

![AET-H743-AIR-PRO front / PDB](AET-H743-AIR-PRO_pin_front.png)

![AET-H743-AIR-PRO power board](AET-H743-AIR-PRO_power_board.png)

## Power supply

Typical battery input is 3-6S LiPo (about 9-25.2V). Up to 8S (33.6V) is supported with the direct-plug power distribution board, but **8S requires an additional external capacitor**.

Onboard / power-board BEC outputs (manufacturer ratings):

- Flight-controller BEC: 5V 5A
- Video transmitter / camera BEC: 9V 3A
- Servo BEC: 5.5V 10A

Connect battery power through the modular power board or the manufacturer-specified power connector. Do not exceed the rated input voltage.

## UART Mapping

All UARTs are DMA capable. Only SERIAL0-5 exist on this board.

Several connectors share the same MCU UART nets. Connect **one device per UART** only.

| SERIAL | MCU    | Default protocol | Connectors / notes |
|--------|--------|------------------|--------------------|
| 0      | USB    | MAVLink2         | USB-C |
| 1      | USART1 | MAVLink2         | Telemetry / FM30 (TX1/RX1) |
| 2      | USART2 | GPS              | GPS / compass (TX2/RX2, with I2C1) |
| 3      | USART3 | RC input         | **Shared UART3:** ELRS (TX+RX), SBUS pad / side SBUS |
| 4      | UART4  | MAVLink2         | External tuning board (TX4/RX4) |
| 5      | UART5  | None             | Analog VTX (TX5) and HD VTX side connector (TX5/RX5) |

## RC Input

RC input defaults to **SERIAL3 (USART3)**. The SBUS pad, ELRS connector, and other UART3 RX nets are the **same** USART3 RX. Connect a receiver to **one** of these only.

There is no dedicated PPM or RCININT pin. SBUS is **not** hardware-inverted on this board; `SERIAL3_OPTIONS` defaults to `1` (InvertRX) for SBUS receivers.

- SBUS: connect to the SBUS pad or any connector carrying UART3_RX. Default `SERIAL3_PROTOCOL` = 23 (RC input).
- ELRS/CRSF: connect to the ELRS connector (UART3 TX+RX). Set `SERIAL3_OPTIONS` = `0`.
- FPort requires `SERIAL3_OPTIONS` = `15`.
- SRXL2 requires `SERIAL3_OPTIONS` = `4` and connects only the TX pin.

See [RC systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for more detail.

## OSD Support

The AET-H743-AIR-PRO supports onboard analog OSD using an AT7456E chip. Connect the analog VTX video path to the VTX connector. The VTX connector provides analog video and 9V power; it is **not** a digital VTX control protocol by default (UART5 protocol defaults to None).

## PWM Output

The AET-H743-AIR-PRO supports up to 11 PWM outputs.

All channels support DShot.

Outputs are grouped and every output within a group must use the same output protocol:

1, 2, 3 are Group 1;

4, 5, 6 are Group 2;

7, 8, 9, 10 are Group 3;

11 (LED) is Group 4;

Output 11 is dedicated to WS2812 LED (NeoPixel), not for motor/servo.

## Battery Monitoring

The board has two voltage sensor inputs and two current sensor inputs (power-board and spare pads). Default parameters:

- `BATT_MONITOR` = 4 (Analog)
- `BATT_VOLT_PIN` = 10
- `BATT_CURR_PIN` = 11
- `BATT_VOLT_MULT` = 11.0
- `BATT_AMP_PERVLT` = 40.0
- `BATT2_VOLT_PIN` = 4
- `BATT2_CURR_PIN` = 34
- `BATT2_VOLT_MULT` = 11.0

Voltage dividers are 1k:10k (0-36V range on the sense pins). For an external current sensor on battery 2, set `BATT2_AMP_PERVLT` to match your sensor.

## Compass

The AET-H743-AIR-PRO has no built-in compass. Use an external I2C compass on I2C1 (for example on the GPS connector). Autoprobing is enabled.

## Analog RSSI

An analog RSSI input is available. `RSSI_ANA_PIN` defaults to 8.

## Camera Switch

GPIO 81 controls the analog camera switch (CAM1/CAM2). Configure a relay if you want RC switching, for example:

- `RELAY1_FUNCTION` = 1
- `RELAY1_PIN` = 81
- `RCx_OPTION` = 34 (Relay1 Control)

## WS2812 LED (NeoPixel)

PWM output 11 is dedicated to WS2812 LED control. Board and NeoPixel notification is enabled by default. To use it:

1. Connect the WS2812 data line to the PWM11 / 2812 output.
2. Set `NTF_LED_LEN` to the number of LEDs.
3. `SERVO11_FUNCTION` = 120 (NeoPixel) is set in `defaults.parm`.

## GPIOs

The motor/servo outputs and other pads are available as ArduPilot GPIOs (for relays, PINIO, etc.).

| Label           | GPIO |
|-----------------|------|
| MOTOR1          | 50   |
| MOTOR2          | 51   |
| MOTOR3          | 52   |
| MOTOR4          | 53   |
| MOTOR5          | 54   |
| MOTOR6          | 55   |
| MOTOR7          | 56   |
| MOTOR8          | 57   |
| MOTOR9          | 58   |
| MOTOR10         | 59   |
| MOTOR11 / LED   | 60   |
| Beeper          | 32   |
| Camera switch   | 81   |

## I2C Buses

- I2C1: external devices (GPS compass, airspeed, etc.)
- I2C2: onboard barometer (SPA06-003)

## CAN Bus

One CAN interface (CAN1) is available on the CAN connector.

## Storage

The board includes an onboard SD NAND chip (CSNP1GCR01-BOW, 1Gbit / 128MB) for data logging. A FAT filesystem is mounted at `/` for log storage.

Flight logs are written to `/APM/LOGxxxx.BIN` on the onboard storage. If the storage fails to mount at boot, try increasing `BRD_SD_SLOWDOWN`.

## Firmware

Firmware for the AET-H743-AIR-PRO can be found [here](https://firmware.ardupilot.org) in sub-folders labeled `AET-H743-AIR-PRO` once the board is published.

## Loading Firmware

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of *.apj firmware files with any ArduPilot compatible ground station.
