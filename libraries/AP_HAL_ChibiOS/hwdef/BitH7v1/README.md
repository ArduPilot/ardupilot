# BitH7v1 Flight Controller

The **BitH7v1** is a flight controller designed around the **STM32H743VIT6** microcontroller with a standard **30.5 x 30.5 mm** mounting pattern. It supports **2S–6S (6–27 V)** battery input, integrated **5V/3A** and **9V/3A** (2A in overview) BEC outputs, dual redundant IMUs, and up to 10 PWM outputs.

## Key Specifications

* **MCU:** STM32H743VIT6, 480 MHz, 1 MB RAM, 2 MB Flash
* **External Oscillator:** 8 MHz (`PH0` / `PH1`)
* **IMUs:** Dual redundant sensors — **BMI270** and **BMI088** (on `SPI2`)
* **Barometer:** **BMP581** (24-bit resolution, 6 Pa accuracy, on `I2C2`)
* **Compass:** **IST8310** (on `I2C2`)
* **Interfaces:**
  * 7x UART (`UART1`, `UART2`, `UART3`, `UART4`, `UART6`, `UART7`, `UART8`)
  * 10x PWM outputs (`M1`–`M10`)
  * 1x I2C (`I2C1` external connector)
  * 1x SPI (`SPI1` external connector)
  * 1x CAN (`FDCAN`)
  * 1x SWD debug port (`SWDIO` / `SWCLK`)
  * 1x USB Type-C connector
  * 1x MicroSD card slot (`SDMMC1`) for flight data logging and Lua scripts
  * 1x Buzzer and 4 LEDs (`RED`, `BLUE`, `GREEN`, `EXT`)
  * 1x `BOOT` button (`BOOT0`)
* **OSD:** External optional (SPI interface OSD module supported)
* **Power & Battery Monitoring:**
  * Input voltage: 2–6S LiPo (6–27 V)
  * BEC outputs: 5V / 3A and 9V / 3A
  * Onboard voltage divider (1:21 ratio) + external current sensor input via ESC connector
* **Physical:**
  * Mounting: 30.5 x 30.5 mm (Φ4 mm)
  * Dimensions: 36 x 36 x 8 mm
  * Weight: 10 g

## UART & SERIAL Mapping (ArduPilot)

| ArduPilot Port | Hardware UART | Default Function / Notes    |
|:-------------- |:------------- |:--------------------------- |
| `SERIAL0`      | USB           | USB / MAVLink console       |
| `SERIAL1`      | `UART1`       | `TELEM1` (MAVLink2)         |
| `SERIAL2`      | `UART2`       | Air Unit / VTX Telemetry    |
| `SERIAL3`      | `UART3`       | GPS (`GNSS`)                |
| `SERIAL4`      | `UART4`       | `TELEM2` (MAVLink2)         |
| `SERIAL5`      | `UART8`       | Not Used by default         |
| `SERIAL6`      | `UART6`       | `RCIN` (DMA-enabled)        |
| `SERIAL7`      | `UART7`       | ESC Telemetry (DMA-enabled) |

> **RC Input Note:** Default RC input is on `UART6` (`RX6` / `PC7`). SBUS signal is inverted on `RX6`; if SBUS is not used, single-wire non-inverted/serial RC protocols can be connected to `RX6` per ArduPilot `SERIAL6_PROTOCOL` settings.

## PWM Output & Timer Groups

The BitH7v1 provides **10 PWM outputs (`M1`–`M10`)**. Outputs in the same timer group must use compatible output protocols (for example, DShot / Bi-directional DShot / normal PWM):

* **Group 1 (`TIM1`):** `M1` (`PE14`), `M2` (`PE13`), `M3` (`PE11`), `M4` (`PE9`) — supports Bi-directional DShot (`CH1`–`CH4`)
* **Group 2 (`TIM3`):** `M5` (`PB1`), `M6` (`PB0`) — supports Bi-directional DShot (`CH5`–`CH6`)
* **Group 3 (`TIM4`):** `M7` (`PD12`), `M8` (`PD13`), `M9` (`PD14`), `M10` (`PD15`) — `CH7`–`CH8` support Bi-directional DShot; `CH9`–`CH10` support DShot

## Battery Monitoring Defaults

Default ArduPilot battery monitoring parameters for this board:

* `BATT_VOLT_PIN`: `10` (`PC0`, 1:21 divider ratio)
* `BATT_CURR_PIN`: `11` (`PC1`, external current sensor via ESC connector)
* `BATT_VOLT_MULT`: `21.2`
* `BATT_CURR_SCALE`: `40.2`

## Pinout Reference

![BitH7v1-front.jpg](BitH7v1-front.jpg)

![BitH7v1-back.jpg](BitH7v1-back.jpg)

### Sensors & Buses

| Subsystem    | Device / Bus     | Signal                  | Pin #             | MCU Pin                        |
|:------------ |:---------------- |:----------------------- |:----------------- |:------------------------------ |
| IMU          | BMI270 (`SPI2`)  | MOSI / MISO / SCLK / CS | 18 / 17 / 84 / 77 | `PC3` / `PC2` / `PD3` / `PA15` |
| IMU          | BMI088 (`SPI2`)  | MOSI / MISO / SCLK      | 18 / 17 / 84      | `PC3` / `PC2` / `PD3`          |
| IMU          | BMI088 (`SPI2`)  | GYRO_CS / ACCEL_CS      | 86 / 85           | `PD5` / `PD4`                  |
| Barometer    | BMP581 (`I2C2`)  | SCL / SDA               | 46 / 47           | `PB10` / `PB11`                |
| Compass      | IST8310 (`I2C2`) | SCL / SDA               | 46 / 47           | `PB10` / `PB11`                |
| External SPI | `SPI1`           | MOSI / MISO / SCK / CS  | 31 / 30 / 29 / 51 | `PA7` / `PA6` / `PA5` / `PB12` |
| External I2C | `I2C1`           | SDA / SCL               | 93 / 92           | `PB7` / `PB6`                  |

### Serial, USB, SD, Motors & System

| Subsystem | Interface / Function  | Signal / Channel              | Pin #             | MCU Pin                                |
|:--------- |:--------------------- |:----------------------------- |:----------------- |:-------------------------------------- |
| UART1     | Telemetry             | TX / RX                       | 68 / 69           | `PA9` / `PA10`                         |
| UART2     | VTX / Air Unit        | TX / RX                       | 24 / 25           | `PA2` / `PA3`                          |
| UART3     | GPS                   | TX / RX                       | 55 / 56           | `PD8` / `PD9`                          |
| UART4     | Telemetry / Auxiliary | TX / RX                       | 22 / 23           | `PA0` / `PA1`                          |
| UART6     | RCIN                  | TX / RX                       | 63 / 64           | `PC6` / `PC7`                          |
| UART7     | ESC Telemetry         | RX                            | 37                | `PE7`                                  |
| UART8     | Auxiliary             | TX / RX                       | 98 / 97           | `PE1` / `PE0`                          |
| Motor PWM | `TIM1`                | M1 / M2 / M3 / M4             | 44 / 43 / 41 / 39 | `PE14` / `PE13` / `PE11` / `PE9`       |
| Motor PWM | `TIM3`                | M5 / M6                       | 35 / 34           | `PB1` / `PB0`                          |
| Motor PWM | `TIM4`                | M7 / M8 / M9 / M10            | 59 / 60 / 61 / 62 | `PD12` / `PD13` / `PD14` / `PD15`      |
| USB       | USB FS/HS             | DM / DP                       | 70 / 71           | `PA11` / `PA12`                        |
| MicroSD   | `SDMMC1`              | D0 / D1 / D2 / D3 / CLK / CMD | 65/66/78/79/80/83 | `PC8`/`PC9`/`PC10`/`PC11`/`PC12`/`PD2` |
| Debug     | SWD                   | SWDIO / SWCLK                 | 72 / 76           | `PA13` / `PA14`                        |
| ADC       | Battery Monitor       | Voltage / Current             | 15 / 16           | `PC0` / `PC1`                          |
| LEDs      | GPIO Output           | RED / BLUE / GREEN / EXT      | 4 / 3 / 5 / 54    | `PE5` / `PE4` / `PE6` / `PB15`         |
| Key       | Boot                  | BOOT0                         | 94                | `BOOT0`                                |
| OSC       | External Crystal      | OSC_IN (8 MHz) / OSC_OUT      | 12 / 13           | `PH0` / `PH1`                          |

## Wiring & External OSD Notes

* **Basic Copter Wiring:** Connect ESC PWM outputs to `M1`–`M4` (and ESC telemetry to `UART7` / `RX7` if used), telemetry radio to `UART1`, GNSS module to `UART3`, and RC receiver to `UART6`.
* **External OSD (Optional):** An external SPI OSD module can be wired to `SPI1` (`MOSI`/`PA7`, `MISO`/`PA6`, `SCK`/`PA5`, `CS`/`PB12`) along with `5V` and `GND`, placed inline between camera and VTX video signals as required by your video setup.

## Firmware Flashing

1. Connect the flight controller to your ground station (e.g., Mission Planner) or build/flash using ArduPilot's `waf` build system for the `BitH7v1` target.
2. Load or verify `BATT_*`, `SERIAL*_PROTOCOL`, compass orientation, and IMU calibration after flashing.
