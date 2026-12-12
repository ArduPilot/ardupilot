# FlyingMoonH743P Flight Controller

The FlyingMoonH743P is a flight controller designed by FlyingMoon.

![FlyingMoonH743P - main connector side](FlyingMoonH743P_side_connectors.jpg)

![FlyingMoonH743P - I/O side](FlyingMoonH743P_side_ports.jpg)

## Where to Buy

Contact [FlyingMoon](https://www.zkuav.com/).

## Specifications

- Processor

  - STM32H743VIT6, 400 MHz, 2 MB flash, LQFP100
  - 8 MHz HSE
  - external FRAM and a microSD socket

- Sensors

  - IMUs on a separate sub-board, connected through the `IMU` FPC. Three IMUs are
    fitted; the inertial sensors are:

    - ADIS-16607 (tactical board) **or** ICM-45686 (cost board) — these two share
      a chip select and are mutually exclusive
    - ICM-42688-P
    - IIM-42653

  - BMP581 barometer (SPI)
  - DPS368 barometer (SPI, driven by the DPS310 driver)
  - RM3100 magnetometer (SPI, on the IMU sub-board)
  - MS4525DO airspeed sensor (I2C, onboard)
  - UM982 dual-antenna RTK GNSS (onboard)

- Interfaces

  - 16 PWM outputs
  - 2 x CAN
  - 2 x I2C (external compass / GPS), one 6-pin header on the top face
  - microSD, USB-C, SWD debug port
  - buzzer, an RGB status indicator (red, green and blue, GPIO 10-12), a yellow LED on GPIO 13 and an SD card LED
  - RTC backup battery

- Power

  - 8 V to 60 V input on the `POWER` connector (XT60), stepped down by a TPS54560
  - low noise LDO for the IMU sub-board supply

- Dimensions

  - 88 x 88 mm, 1 mm corner radius

## Board layout

Top layer:

![FlyingMoonH743P top layer](FlyingMoonH743P_top.jpg)

Bottom layer:

![FlyingMoonH743P bottom layer](FlyingMoonH743P_bottom.jpg)

## Connectors

The drawing below maps every connector: `MAIN` and the XT60 on the lower half, all
the others on the upper half.

![Connectors](FlyingMoonH743P_connectors.png)

## MAIN connector

Every vehicle connection goes through `MAIN`, a 44-way high-density D-sub in three
rows of 15, 15 and 14 pins. Looking at the connector face, pin 1 is the leftmost
pin of the top row, the end furthest from the XT60; the rows then read left to
right.

| Pin | Signal | Function |
|-----|--------|----------|
| 1 | `M1` | PWM output 1 |
| 2 | `M2` | PWM output 2 |
| 3 | `M3` | PWM output 3 |
| 4 | `M4` | PWM output 4 |
| 5 | `M5` | PWM output 5 |
| 6 | `M6` | PWM output 6 |
| 7 | `M7` | PWM output 7 |
| 8 | `M8` | PWM output 8 |
| 9 | `GND` | ground |
| 10 | `CAN2H` | CAN bus 2 high |
| 11 | `CAN2L` | CAN bus 2 low |
| 12 | `CAN1H` | CAN bus 1 high |
| 13 | `CAN1L` | CAN bus 1 low |
| 14 | `SBUS` | RC input, timer pulse capture |
| 15 | `+5V` | 5 V output |
| 16 | `M9` | PWM output 9 |
| 17 | `M10` | PWM output 10 |
| 18 | `M11` | PWM output 11 |
| 19 | `M12` | PWM output 12 |
| 20 | `M13` | PWM output 13 |
| 21 | `M14` | PWM output 14 |
| 22 | `M15` | PWM output 15 |
| 23 | `M16` | PWM output 16 |
| 24 | `GND` | ground |
| 25 | `SDA1` | I2C bus 1 data |
| 26 | `SCL1` | I2C bus 1 clock |
| 27 | `SDA2` | I2C bus 2 data |
| 28 | `SCL2` | I2C bus 2 clock |
| 29 | `RSSI` | analog RSSI input |
| 30 | `ADC` | spare analog input |
| 31 | `D1` | GPIO 1 |
| 32 | `D2` | GPIO 2 |
| 33 | `D3` | GPIO 3 |
| 34 | `D4` | GPIO 4 |
| 35 | `D5` | GPIO 5 |
| 36 | `SAFE` | safety switch input |
| 37 | `SAFELED` | safety switch indicator LED |
| 38 | `GPSTX2` | SERIAL4 transmit (second GPS) |
| 39 | `GPSRX2` | SERIAL4 receive |
| 40 | `TELEMTX2` | SERIAL2 transmit |
| 41 | `TELEMRX2` | SERIAL2 receive |
| 42 | `BATI` | battery current sense input, from an external power module |
| 43 | `BATV` | battery voltage sense input, from an external power module |
| 44 | `+V` | servo rail voltage sense |

The signals that have a section of their own are all on this connector: RC input
on pin 14, both CAN buses on pins 10-13, SERIAL2 on pins 40-41 and SERIAL4 on
pins 38-39.

## Top-face connectors

`I2C`, 6 pins, numbered on the connector face — both I2C buses are brought out
here:

| Pin | Signal | Function |
|-----|--------|----------|
| 1 | `GND` | ground |
| 2 | `SDA2` | I2C bus 2 data |
| 3 | `SCL2` | I2C bus 2 clock |
| 4 | `SCL1` | I2C bus 1 clock |
| 5 | `SDA1` | I2C bus 1 data |
| 6 | `+5V` | 5 V output |

The rest of the top face, none of which has pin numbers:

| Item | What it is |
|------|------------|
| `MAIN` | the 44-way high-density D-sub, in its own section above |
| `POWER` | XT60 battery input, 8 V to 60 V |
| USB-C | console and MAVLink (SERIAL0); the socket carries no silkscreen |
| `IMU` | 12-pin FPC to the IMU sub-board |
| `BT` | RTC backup battery (MS621T, kept charged through `VBT`) |
| `RGB` | status indicator, red / green / blue (`LED_RED`, `LED_GREEN`, `LED_BLUE`, GPIO 10-12) |
| `Y` | yellow LED (`LED_YELLOW`, GPIO 13), a user output, not part of the status display |
| `SD` | SD-card indicator LED, beside the microSD socket |

## Bottom-face connectors

`TELEM`, 4 pins, numbered on the connector face — SERIAL1:

| Pin | Signal | Function |
|-----|--------|----------|
| 1 | `GND` | ground |
| 2 | `TX` | SERIAL1 transmit |
| 3 | `RX` | SERIAL1 receive |
| 4 | `+5V` | 5 V output |

The rest of the bottom face, none of which has pin numbers:

| Item | What it is |
|------|------------|
| `GPS0`, `GPS1` | SMA sockets for the two UM982 antennas, RF plus DC for active antennas |
| `TF` | microSD socket |
| `BUZZ` | buzzer, driven as a PWM alarm |
| static, dynamic | the two pressure ports, feeding the MS4525DO airspeed sensor over an external air path |

## IMU sub-board

The IMU board carries the inertial sensors and the magnetometer, and connects to
the main board with a 12-pin FPC.

Top layer:

![IMU sub-board, top layer](FlyingMoonH743P_imu_top.jpg)

Bottom layer:

![IMU sub-board, bottom layer](FlyingMoonH743P_imu_bottom.jpg)

Two variants are produced. The tactical variant fits the ADIS-16607 in place of
the ICM-45686; the other two IMU positions are the same on both boards.

Top layer:

![IMU sub-board with ADIS-16607, top layer](FlyingMoonH743P_imuh_top.jpg)

Bottom layer:

![IMU sub-board with ADIS-16607, bottom layer](FlyingMoonH743P_imuh_bottom.jpg)

The FPC pin order is reversed between the two boards, because the sub-board
connector is placed on the opposite side:

| Pin | Main board      | Sub-board       |
|-----|-----------------|-----------------|
| 1   | +5V             | RM3100CS        |
| 2   | GND             | SPI1SCK         |
| 3   | ADIS_SYNC       | SPI1MISO        |
| 4   | DPS368CS        | SPI1MOSI        |
| 5   | BMP581CS        | ICM42688CS      |
| 6   | IIM42653CS      | ADIS_ICM45686CS |
| 7   | ADIS_ICM45686CS | IIM42653CS      |
| 8   | ICM42688CS      | BMP581CS        |
| 9   | SPI1MOSI        | DPS368CS        |
| 10  | SPI1MISO        | ADIS_SYNC       |
| 11  | SPI1SCK         | GND             |
| 12  | RM3100CS        | +5V             |

## Compass

The FlyingMoonH743P has a built-in RM3100 compass on the IMU sub-board. Due to
potential interference, the autopilot is usually used with an external I2C compass
as part of a GPS/Compass combination.

## GNSS

The board carries a UM982 dual-antenna RTK GNSS receiver, so no external GPS
module is needed. The two antennas connect to SMA sockets and are fed with DC for
active antennas:

| Connector | Antenna | Use |
|-----------|---------|-----|
| `GPS0` | primary | rover / moving-base antenna |
| `GPS1` | secondary | second antenna, required for moving-baseline heading |

The receiver uses a single UART, on SERIAL3. The second antenna only carries RF,
so moving-baseline heading arrives on the same port as the position. SERIAL4 is
left free for an external GPS.

The hwdef sets `HAL_GPS1_TYPE_DEFAULT` to 25 (Unicore moving-baseline NMEA), so
SERIAL3 finds the receiver with no parameter change: `GPS1_TYPE`'s own default,
AUTO, does not probe the NMEA drivers.

For heading, the two antennas' positions have to be given, and the EKF told to
take yaw from the receiver:

| Parameter | Value |
|-----------|-------|
| `GPS1_TYPE` | 25 (Unicore moving-baseline NMEA, set by default) |
| `GPS1_MB_TYPE` | 1 (relative to a fixed baseline; there is no alternate GPS instance) |
| `GPS1_MB_OFS_X` | primary antenna's X offset from the secondary antenna, m, body frame |
| `GPS1_MB_OFS_Y` | primary antenna's Y offset from the secondary antenna, m |
| `GPS1_MB_OFS_Z` | primary antenna's Z offset from the secondary antenna, m |
| `EK3_SRC1_YAW` | 2 (GPS) |

## UART mapping

| SERIAL | Connector | TX DMA | RX DMA | Default protocol |
|--------|-----------|--------|--------|------------------|
| SERIAL0 | USB-C | - | - | MAVLink2 |
| SERIAL1 | `TELEM` | yes | yes | MAVLink2 |
| SERIAL2 | `MAIN` | yes | yes | MAVLink2 |
| SERIAL3 | UM982 | no | yes | GPS |
| SERIAL4 | `MAIN` | no | yes | GPS |
| SERIAL5 | not broken out | no | no | none |

SERIAL5 (UART5) is a spare port that the RTOS debug console can use; it is not
brought out to any connector.

## RC input

RC input is pin 14 (`SBUS`) of the `MAIN` connector, in timer pulse-capture mode
(TIM8_CH1, `RCININT`, pull-down).

This handles the pulse-width protocols: SBUS, DSM/DSM2/DSMX and PPM.

CRSF and ELRS are serial protocols and cannot be decoded from a pulse-capture
pin. Use SERIAL2 on `MAIN`, which has DMA in both directions, with
`SERIAL2_PROTOCOL` = 23 (RCIN); see
[RC Systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for the
other bi-directional protocols.

## PWM output groups

The 16 outputs are split across four timers, so changing the rate of one group
does not affect the others:

| Outputs | Timer | DShot |
|---------|-------|-------|
| PWM 1 - 4 | TIM5 | bi-directional |
| PWM 5 - 8 | TIM1 | bi-directional |
| PWM 9 - 12 | TIM4 | bi-directional |
| PWM 13 - 16 | TIM3 | one-way |

All outputs within the same group must use the same protocol (e.g. all PWM or all
DShot).

`BIDIR` is set on one channel of each timer pair, which is what bi-directional
DShot needs in order to read telemetry back. TIM3 has no `BIDIR` channel, so
outputs 13 - 16 run one-way DShot.

PWM 1 - 16 are GPIO 50 - 65, which they use when `SERVOn_FUNCTION` is -1.
Note that `SERVOn_FUNCTION` 51 - 66 are the RCIN1 - 16 pass-through functions,
not these outputs.

## CAN

Both CAN buses are on the `MAIN` connector, pins 10-13. The protocol drivers
default to 0, so they have to be enabled before use:

| Parameter | Value |
|-----------|-------|
| `CAN_P1_DRIVER` | 1 |
| `CAN_P2_DRIVER` | 1 |

## Airspeed

The airspeed sensor is an MS4525DO on the I2C bus, fitted on the board. It is
detected automatically, so it only needs to be enabled:

| Parameter | Value |
|-----------|-------|
| `ARSPD_TYPE` | 1 (I2C MS4525) |

## Analog inputs

| Function | ADC pin | Parameter | Type |
|----------|---------|-----------|------|
| Analog airspeed (spare) | 10 | `ARSPD_PIN` 10 | `ARSPD_TYPE` 2 |
| Analog RSSI | 11 | `RSSI_ANA_PIN` 11 | `RSSI_TYPE` 1 |
| Battery current | 12 | `BATT_CURR_PIN` 12 | - |
| Battery voltage | 13 | `BATT_VOLT_PIN` 13 | - |
| 5V rail | 4 | - | - |
| Servo rail | 8 | - | - |

The RSSI pin, the two battery pins and the spare analog airspeed pin are set in
the hwdef, so only `RSSI_TYPE` and `ARSPD_TYPE` need to be set. Use `ARSPD_TYPE`
2 to drive an analog airspeed sensor from pin 30 instead of the onboard I2C one.
`ARSPD_PIN` defaults to 10 on Plane; on other vehicles the pin default is 15, so
`ARSPD_PIN` has to be set to 10 as well.

## Relays and GPIO

`EXTERN_GPIO1` - `EXTERN_GPIO5` are GPIO 1 - 5, on pins 31-35 of `MAIN`, and
default to `RELAY1` - `RELAY5`:

| GPIO | Default |
|------|---------|
| GPIO 1 - 5 | `RELAY1` - `RELAY5` |

All five are outputs driven low, in the bootloader and in the main firmware, so a
camera trigger, a payload release or an engine start wired active-high does not
get a pulse when the board is powered up. `hwdef-bl.dat` sets the same five pins
low, so the bootloader window is covered as well.

A board already in service only gets the bootloader half after its bootloader is
updated: the flight firmware embeds the bootloader binary, and a bootloader update
writes over what is on the board. The firmware half applies as soon as the flight
firmware is updated.

They are still floating from reset until the bootloader reaches its GPIO setup, so
a load that must stay inactive even in that instant needs an external pull-down.
On an engine starter that is worth fitting.

`RELAYn_INVERTED` works the other way: with `RELAYn_INVERTED=1` (an active-low
load) the pin is driven low from GPIO setup until `relay.init()`, which is the
active state for that load. An external pull-up cannot help there - it would be
fighting an active output - so an active-low load needs an inverting or
active-high interface to stay off during boot.

GPIO 1 - 3 are PC15, PC14 and PC13, which are supplied from the backup domain.
RM0433 section 6.4.4 says those pins "must not be used as current sources", so
treat them as logic-level outputs: drive a logic input, not an LED or an
opto-isolated relay module directly.

## Other connectors

| Connector | Function |
|-----------|----------|
| `POWER` | battery input (XT60), 8 V to 60 V |
| `TELEM` | 4-pin telemetry UART |
| `I2C` | 6-pin external I2C (compass / GPS) |
| `TF` | microSD socket |
| USB-C | USB-C socket (no silkscreen label) |
| `IMU` | 12-pin FPC to the IMU sub-board |
| `BT` | RTC backup battery (MS621T, kept charged through `VBT`) |
| `BUZZ` | buzzer, driven as a PWM alarm |
| `RGB` | status indicator: red, green and blue in one RGB LED, driven by AP_Notify on GPIO 10-12 |
| `Y` | yellow LED on GPIO 13 (`LED_YELLOW`), a user output — the same arrangement as the earlier FlyingMoon boards |
| `SD` | SD card indicator LED |
| `VUSB` | diode (SOD-123F) from USB VBUS to the 5 V rail; it is fitted, not a jumper, so USB alone can power the board and the vehicle supply cannot feed back into the USB port |

## Battery monitor

The analog voltage and current sense inputs are on pins 42 and 43 of `MAIN`
(`BATI`, `BATV`). They take the outputs of an external power module: the
FlyingMoon `PMU`, `PMUH` and `PMUHV` all put `+5V`, `GND` and the two analog
sense lines on a 6-pin lead, and nothing is sensed on the board itself. On the
`PMU` the lead is wired:

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|-----|---|---|---|---|---|---|
| Signal | `V` | `I` | `GND` | `GND` | `+5V` | `+5V` |

`V` goes to `BATV` on pin 43 and `I` to `BATI` on pin 42. The `GND` and `+5V`
pins of the lead are outputs for external equipment - the receiver, a gimbal, a
telemetry radio - not for the flight controller, which is powered from `POWER`.
`+5V` on `MAIN` pin 15 is a 5 V output from the board's own rail: a receiver
can be powered from pin 15 or from the `PMU` lead's `+5V`, but the two
supplies must not be connected together.

![PMU module](FlyingMoonH743P_pmu.jpg)

![PMU 6-pin lead](FlyingMoonH743P_pmu_pinout.png)

The scales below belong to the module, not to the flight controller:

| Module | Voltage divider | Current sensor | `BATT_VOLT_MULT` | `BATT_AMP_PERVLT` |
|--------|-----------------|----------------|------------------|-------------------|
| `PMU` | 21k / 1k | `MAX4080S` across a `WSLP5931` 0.3 mOhm shunt | 22 | 55.55 |
| `PMUH` | 20k + 1k / 1k | `ACS772` Hall sensor, 10 mV/A, op-amp x2 | 22 | 50 |
| `PMUHV` | 196k + 2k + 1k / 1k | `ACS772` Hall sensor, 10 mV/A, op-amp x2 | 200 | 50 |

`PMU` is also built with a selectable shunt, and the current scale follows the
part fitted: with the `MAX4080S` at 60 V/V a 0.3 mOhm shunt gives 55.55 A/V and a
0.5 mOhm shunt gives 33.3 A/V. `PMUHV` is the high voltage variant and pairs its
200:1 divider with the same Hall sensor.

On the flight controller side pins 42 and 43 run through a 10k / 10k divider
before the ADC, and the `SCALE(2)` on those ADC lines in the hwdef cancels it, so
the values below are referred to the output of the power module. `+V` on pin 44
uses a 30k / 10k divider with `SCALE(4)` for the servo rail.

`BATT_MONITOR` defaults to 4 (analog voltage and current), which is the setting
for `PMU`:

| Parameter | Value |
|-----------|-------|
| `BATT_MONITOR` | 4 (default) |
| `BATT_VOLT_PIN` | 13 |
| `BATT_CURR_PIN` | 12 |
| `BATT_VOLT_MULT` | 22 |
| `BATT_AMP_PERVLT` | 55.55 |

Check both scales against the module fitted before flight: the defaults above
are the `PMU` values, and the other two modules need `BATT_AMP_PERVLT` 50 -
`PMUHV` also needs `BATT_VOLT_MULT` 200.

## Loading firmware

Firmware for the FlyingMoonH743P is available from
[ArduPilot Firmware Server](https://firmware.ardupilot.org) under the
`FlyingMoonH743P` target.

The board comes pre-installed with an ArduPilot compatible bootloader, allowing
the loading of `*.apj` firmware files with any ArduPilot compatible ground
station. The bootloader is at the start of flash (first 128 kB); no separate
driver or DFU tool is needed.

## Note on IMU probe order

Both BOM variants share a single firmware. The IMU declaration order in the hwdef
is:

```text
adis16607 -> icm42688 -> icm45686 -> iim42653
```

The ADIS-16607 and the ICM-45686 sit behind the same chip select, so only one of
them is ever fitted. A failed probe does not take an instance number, which
means:

- tactical board (ADIS-16607 fitted): INS1 = ADIS-16607
- cost board (ICM-45686 fitted): INS1 = ICM-42688-P, INS2 = ICM-45686

As a consequence `INS_ENABLE_MASK` bit order follows the declaration order above,
not the resulting instance number.

The `ICM-42688-P` / `ICM-45686` / `IIM-42653` variants have been tested on
hardware. The ADIS-16607 variant has not been tested on hardware yet - that part
is subject to procurement restrictions, so no board with it fitted exists at the
moment - and its mounting rotation and the `ADIS_SYNC` path are therefore
unverified.

## Note on ADIS-16607 synchronisation

The ADIS-16607 requires an external data-ready clock. On this board it is
generated on the **main board** by a 4.096 MHz oscillator feeding a 74HC4060
divider, giving 4 kHz on Q10, which reaches the sensor through the FPC as
`ADIS_SYNC`. The MCU does not drive this signal; it is declared as a sync input
in the hwdef.
