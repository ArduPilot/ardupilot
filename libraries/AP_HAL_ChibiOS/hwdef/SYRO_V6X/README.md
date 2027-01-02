# SYRO_V6X Flight Controller

The SYRO_V6X is based on the Pixhawk® Autopilot FMUv6X Standard, Autopilot Bus Standard, and connector Standard.

## Where to Buy

The SYRO_V6X is available from [SYRO](https://syrorobotics.com/).

## Features

- STM32H753 microcontroller
- 3 IMUs: 2x ICM45686  and BMI088
- builtin BMM350 magnetometer
- Barometers: 2x BMP581
- microSD card slot
- USB-TypeC port
- 1 ETH network interface
- 7 UARTs plus USB
- 16 PWM outputs
- 3 external I2C ports
- 2 CAN ports (two independent CAN buses)

## Pinout

![SYRO_V6X-pinout.png](SYRO_V6X.png)

Pin 1 is marked on each connector. TX and RX are seen from the autopilot: connect TX to the RX of the external device.
ArduPilot I2C bus numbers are given in brackets (I2C4 is bus 0 and internal only).

### TELEM1, TELEM2, TELEM3 - 6 pin JST-GH

| Pin | TELEM1 (SERIAL1) | TELEM2 (SERIAL2) | TELEM3 (SERIAL5) |
|-----|------------------|------------------|------------------|
| 1   | 5V               | 5V               | 5V               |
| 2   | UART7_TX         | UART5_TX         | USART2_TX        |
| 3   | UART7_RX         | UART5_RX         | USART2_RX        |
| 4   | UART7_CTS        | UART5_CTS        | USART2_CTS       |
| 5   | UART7_RTS        | UART5_RTS        | USART2_RTS       |
| 6   | GND              | GND              | GND              |

### GPS1 - 10 pin JST-GH

| Pin | Signal               |
|-----|----------------------|
| 1   | 5V                   |
| 2   | USART1_TX (SERIAL3)  |
| 3   | USART1_RX (SERIAL3)  |
| 4   | I2C1_SCL (bus 1)     |
| 5   | I2C1_SDA (bus 1)     |
| 6   | SAFETY_SWITCH_IN     |
| 7   | SAFETY_SWITCH_LED    |
| 8   | 3.3V                 |
| 9   | BUZZER               |
| 10  | GND                  |

### GPS2 - 6 pin JST-GH

| Pin | Signal              |
|-----|---------------------|
| 1   | 5V                  |
| 2   | UART8_TX (SERIAL4)  |
| 3   | UART8_RX (SERIAL4)  |
| 4   | I2C2_SCL (bus 2)    |
| 5   | I2C2_SDA (bus 2)    |
| 6   | GND                 |

### UART4 & I2C - 7 pin JST-GH

| Pin | Signal              |
|-----|---------------------|
| 1   | 5V                  |
| 2   | UART4_TX (SERIAL6)  |
| 3   | UART4_RX (SERIAL6)  |
| 4   | I2C3_SCL (bus 3)    |
| 5   | I2C3_SDA (bus 3)    |
| 6   | NFC_GPIO (GPIO 60)  |
| 7   | GND                 |

### I2C - 4 pin JST-GH

| Pin | Signal            |
|-----|-------------------|
| 1   | 5V                |
| 2   | I2C3_SCL (bus 3)  |
| 3   | I2C3_SDA (bus 3)  |
| 4   | GND               |

### CAN1, CAN2 - 4 pin JST-GH

| Pin | CAN1   | CAN2   |
|-----|--------|--------|
| 1   | 5V     | 5V     |
| 2   | CAN1_H | CAN2_H |
| 3   | CAN1_L | CAN2_L |
| 4   | GND    | GND    |

### POWER1, POWER2 - 6 pin Molex Micro-Lock Plus

| Pin | POWER1           | POWER2           |
|-----|------------------|------------------|
| 1   | 5V IN            | 5V IN            |
| 2   | 5V IN            | 5V IN            |
| 3   | I2C1_SCL (bus 1) | I2C2_SCL (bus 2) |
| 4   | I2C1_SDA (bus 1) | I2C2_SDA (bus 2) |
| 5   | GND              | GND              |
| 6   | GND              | GND              |

### ADIO - 8 pin JST-GH

| Pin | Signal                          |
|-----|---------------------------------|
| 1   | 5V                              |
| 2   | FMU_CAP1 (GPIO 58)              |
| 3   | FMU_BOOTLOADER                  |
| 4   | FMU_RST_REQ                     |
| 5   | nARMED                          |
| 6   | ADC1_3V3 (ADC pin 13, 3.3V max) |
| 7   | ADC1_6V6 (ADC pin 12, 6.6V max) |
| 8   | GND                             |

### SPI - 11 pin JST-GH

This port is SPI6. It is not used by ArduPilot.

| Pin | Signal     |
|-----|------------|
| 1   | 5V         |
| 2   | SPI6_SCK   |
| 3   | SPI6_MISO  |
| 4   | SPI6_MOSI  |
| 5   | SPI6_CS1   |
| 6   | SPI6_CS2   |
| 7   | SPI6_SYNC  |
| 8   | SPI6_DRDY1 |
| 9   | SPI6_DRDY2 |
| 10  | SPI6_RESET |
| 11  | GND        |

### DSM/SBUS RC (SBUS IN) - 5 pin JST-GH

| Pin | Signal                   |
|-----|--------------------------|
| 1   | 5V                       |
| 2   | SBUS/DSM IN (IO MCU)     |
| 3   | RSSI IN                  |
| 4   | 3.3V (for Spektrum)      |
| 5   | GND                      |

### PPM IN - 3 pin JST-GH

| Pin | Signal  |
|-----|---------|
| 1   | 5V      |
| 2   | PPM IN  |
| 3   | GND     |

### SBUS OUT - 3 pin JST-GH

| Pin | Signal        |
|-----|---------------|
| 1   | Not connected |
| 2   | SBUS OUT      |
| 3   | GND           |

### ETH - 4 pin JST-GH

| Pin | Signal |
|-----|--------|
| 1   | RX-    |
| 2   | RX+    |
| 3   | TX-    |
| 4   | TX+    |

### USB - 4 pin JST-GH

| Pin | Signal |
|-----|--------|
| 1   | VBUS   |
| 2   | D-     |
| 3   | D+     |
| 4   | GND    |

### FMU DEBUG - 10 pin JST-SH

| Pin | Signal                    |
|-----|---------------------------|
| 1   | 3.3V                      |
| 2   | USART3_TX (SERIAL7)       |
| 3   | USART3_RX (SERIAL7)       |
| 4   | SWDIO                     |
| 5   | SWCLK                     |
| 6   | SPI6_SCK                  |
| 7   | NFC_GPIO (GPIO 60)        |
| 8   | FMU3 (GPIO 52)            |
| 9   | nRST                      |
| 10  | GND                       |

### IO DEBUG - 10 pin JST-SH

| Pin | Signal          |
|-----|-----------------|
| 1   | 3.3V            |
| 2   | IO_USART1_TX    |
| 3   | Not connected   |
| 4   | IO_SWDIO        |
| 5   | IO_SWCLK        |
| 6   | IO_SWO          |
| 7   | IO_GPIO1        |
| 8   | IO_GPIO2        |
| 9   | IO_nRST         |
| 10  | GND             |

### IO/FMU - 3 pin servo headers

Each output (IO 1-8 (MAIN), FMU 1-8 (AUX)) has ground (-), servo power (+) and signal (S). The servo power rail is not powered by the autopilot.

## UART Mapping

Default mapping and protocols are shown below. All UARTs have full DMA capability.

| Port    | UART   | Connector     | Protocol |
|---------|--------|---------------|----------|
| SERIAL0 | USB    | USB-C / USB   | MAVLink2 |
| SERIAL1 | UART7  | TELEM1        | MAVLink2 |
| SERIAL2 | UART5  | TELEM2        | MAVLink2 |
| SERIAL3 | USART1 | GPS 1         | GPS      |
| SERIAL4 | UART8  | GPS 2         | GPS      |
| SERIAL5 | USART2 | TELEM3        | MAVLink2 |
| SERIAL6 | UART4  | UART4 & I2C   | None     |
| SERIAL7 | USART3 | FMU DEBUGGER  | None     |
| SERIAL8 | USB    | USB (OTG2)    | MAVLink2 |

The TELEM1, TELEM2 and TELEM3 ports have RTS/CTS pins, the other UARTs do not
have RTS/CTS.

The USART3 connector is labelled debug, but is available as a general purpose UART with ArduPilot.

## RC Input

RC input is configured on the port marked SBUS IN for all unidirectional protocols.

To allow CRSF/ELRS and the embedded telemetry available in FPort, CRSF, and SRXL2 receivers, a full UART, such as SERIAL6 (UART4), would need to be used for receiver connections. CRSF/ELRS in particular requires a UART with DMA capability for reliable operation. Below are example settings for the SERIALn parameters of the UART used.

`SERIALn_PROTOCOL` should be set to `23` (RCIN).

- FPort requires `SERIALn_OPTIONS` be set to `15`, with the FPort signal connected to the RX pin.
- CRSF requires `SERIALn_OPTIONS` be set to `0`.
- SRXL2 requires `SERIALn_OPTIONS` be set to `4` and connects only the TX pin.

See [RC Systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for details for each protocol.

## PWM Output

The SYRO_V6X supports up to 16 PWM outputs. First 8 outputs (labelled IO1 to IO8) are the "main" outputs. It is controlled by a dedicated STM32F103 IO controller. IO1-4 support Bi-Directional DShot. DShot on IO1-8 needs BRD_IO_DSHOT=1 and a reboot.

The remaining 8 outputs (labelled FMU 1-8) are the "auxiliary" outputs. These are directly attached to the STM32H753 and support all PWM protocols, except FMU7 and FMU8 which only support PWM protocols. The first 6 of the auxiliary PWM outputs support BDShot.

The 8 main PWM outputs are in 3 groups:

- IO1, 2 in group1 (TIM2)
- IO3, 4 in group2 (TIM4)
- IO5 - 8 in group3 (TIM3)

The 8 auxiliary PWM outputs are in 3 groups:

- FMU 1, 2, 3 and 4 in group1 (TIM5)
- FMU 5 and 6 in group2 (TIM4)
- FMU 7 and 8 in group3 (TIM12)

Channels within the same group need to use the same output rate. If any channel in a group uses DShot then all channels in the group need to use DShot.

## Battery Monitoring

The board has two I2C power monitor connectors, POWER 1 and POWER 2.

The default battery parameters are:

- `BATT_MONITOR` = 21 (INA2xx on POWER 1)

To use a second power module on POWER 2, set `BATT2_MONITOR` = 21 and `BATT2_I2C_BUS` = 2, then reboot.

## Compass

The SYRO_V6X has a built-in BMM350 compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## GPIOs

The auxiliary PWM ports and some pins can be used as GPIOs (relays, buttons, RPM etc).

The numbering of the GPIOs for PIN variables in ArduPilot is:

- FMU1 50
- FMU2 51
- FMU3 52
- FMU4 53
- FMU5 54
- FMU6 55
- FMU7 56
- FMU8 57
- FMU_CAP1 58
- NFC_GPIO 60
- IO(1) 101
- IO(2) 102
- IO(3) 103
- IO(4) 104
- IO(5) 105
- IO(6) 106
- IO(7) 107
- IO(8) 108

## RSSI

The RSSI pin is an analog input. Set RSSI_TYPE = 1, and RSSI_ANA_PIN = 103 to use it. Many RC input protocols include RSSI in their data stream. Set RSSI_TYPE = 3 in those cases.

## Analog inputs

The SYRO_V6X has 2 analog inputs on the ADIO connector.

- ADIO pin 6, 3.3V max: ADC pin 13
- ADIO pin 7, 6.6V max: ADC pin 12

## CAN

The SYRO_V6X has two independent CAN buses. DroneCAN is enabled by default on both the CAN1 and CAN2 connectors.

## Loading Firmware

Firmware for these boards can be found at [ArduPilot Firmware Server](https://firmware.ardupilot.org) in sub-folders labeled "SYRO_V6X".

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of \*.apj firmware files with any ArduPilot compatible ground station.
