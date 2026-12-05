# FlyingMoonH743P Flight Controller

The FlyingMoonH743P is a flight controller designed by FlyingMoon, and is the
successor of the [FlyingMoonH743](../FlyingMoonH743).

![FlyingMoonH743P - main connector side](FlyingMoonH743P_side_connectors.jpg)

![FlyingMoonH743P - I/O side](FlyingMoonH743P_side_ports.jpg)

## Where to Buy

Contact FlyingMoon.

## Specifications

- Processor

  - STM32H743VIT6, 400 MHz, 2 MB flash, LQFP100
  - 8 MHz HSE
  - external FRAM and a microSD socket

- Sensors

  - IMUs on a separate sub-board, connected through a 12-pin FPC. Three IMUs are
    fitted; the inertial sensors are:

    - ADIS-16607 (tactical board) **or** ICM-45686 (cost board) — these two share
      a chip select and are mutually exclusive
    - ICM-42688-P
    - IIM-42653

  - BMP581 barometer (SPI)
  - DPS368 barometer (SPI, driven by the DPS310 driver)
  - RM3100 magnetometer (SPI)

- Interfaces

  - 16 PWM outputs
  - 2 x CAN
  - 2 x I2C (external compass / GPS)
  - microSD
  - USB-C
  - SWD debug port

- Power

  - 5 V input
  - low noise LDO for the IMU sub-board supply

- Dimensions

  - 88 x 88 mm, 1 mm corner radius

## Board layout

Top layer:

![FlyingMoonH743P top layer](FlyingMoonH743P_top.jpg)

Bottom layer:

![FlyingMoonH743P bottom layer](FlyingMoonH743P_bottom.jpg)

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

## UART mapping

| SERIAL | Device | TX pin | RX pin | Typical use |
|--------|--------|--------|--------|-------------|
| SERIAL0 | USB (OTG1) | PA11 (D-) | PA12 (D+) | console |
| SERIAL1 | USART1 | PB6 | PB7 | TELEM1 |
| SERIAL2 | UART4 | PC10 | PC11 | TELEM2 |
| SERIAL3 | USART2 | PD5 | PD6 | GPS1 |
| SERIAL4 | USART3 | PD8 | PD9 | GPS2 |
| SERIAL5 | UART5 | PC12 | PD2 | spare / debug console |

## RC input

RC input is on `PC6`, in timer pulse-capture mode:

- `PC6` — TIM8_CH1, RCININT, pull-down

This handles the pulse-width protocols: SBUS, DSM/DSM2/DSMX and PPM on the `RCIN`
pad.

CRSF and ELRS are serial protocols and cannot be decoded from a pulse-capture
pin. Use one of the UARTs above with `SERIALn_PROTOCOL` set to 23 (RCIN).

## PWM output groups

The 16 outputs are split across four timers, so changing the rate of one group
does not affect the others:

| Outputs | Timer | Pins | DShot |
|---------|-------|------|-------|
| PWM 1 - 4 | TIM5 | PA0, PA1, PA2, PA3 | bi-directional |
| PWM 5 - 8 | TIM1 | PE9, PE11, PE13, PE14 | bi-directional |
| PWM 9 - 12 | TIM4 | PD12, PD13, PD14, PD15 | bi-directional |
| PWM 13 - 16 | TIM3 | PB4, PC7, PC8, PC9 | one-way |

`BIDIR` is set on one channel of each timer pair (PA0, PA2, PE9, PE13, PD12 and
PD14), which is what bi-directional DShot needs in order to read telemetry back.
TIM3 has no `BIDIR` channel, so outputs 13 - 16 run one-way DShot.

PWM 1 - 16 are GPIO 50 - 65, which they use when `SERVOn_FUNCTION` is -1.
Note that `SERVOn_FUNCTION` 51 - 66 are the RCIN1 - 16 pass-through functions,
not these outputs.

## CAN

Both CAN buses are brought out to the `CAN1` and `CAN2` connectors. The protocol
drivers default to 0, so they have to be enabled before use:

| Parameter | Value |
|-----------|-------|
| `CAN_P1_DRIVER` | 1 |
| `CAN_P2_DRIVER` | 1 |

## Analog inputs

| Function | Pin | ADC pin | Parameter |
|----------|-----|---------|-----------|
| Analog airspeed | PC0 | 10 | `ARSPD_PIN` 10 |
| Analog RSSI | PC1 | 11 | `RSSI_ANA_PIN` 11 |
| Battery current | PC2 | 12 | `BATT_CURR_PIN` 12 |
| Battery voltage | PC3 | 13 | `BATT_VOLT_PIN` 13 |
| 5V rail | PC4 | 4 | - |
| Servo rail | PC5 | 8 | - |

The two battery pins are set by default; the airspeed and RSSI pins need
`ARSPD_PIN` and `RSSI_ANA_PIN` set explicitly if those sensors are used.

## Relays and GPIO

`EXTERN_GPIO1` - `EXTERN_GPIO5` are GPIO 1 - 5, and default to `RELAY1` -
`RELAY5`:

| GPIO | Pin |
|------|-----|
| GPIO 1 | PC15 |
| GPIO 2 | PC14 |
| GPIO 3 | PC13 |
| GPIO 4 | PE6 |
| GPIO 5 | PE4 |

## Battery monitor

The board has a built in voltage and current sense on the `POWER` connector:

| Parameter | Value |
|-----------|-------|
| `BATT_VOLT_PIN` | 13 (PC3) |
| `BATT_CURR_PIN` | 12 (PC2) |
| `BATT_VOLT_MULT` | 22 |
| `BATT_AMP_PERVLT` | 55.55 |

Check these against the actual power module before flight; the current scale in
particular depends on the shunt resistor fitted.

## Loading firmware

Connect the board over USB and upload the `.apj` from Mission Planner or
QGroundControl. The bootloader is at the start of flash (first 128 kB); no
separate driver or DFU tool is needed.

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

## Note on ADIS-16607 synchronisation

The ADIS-16607 requires an external data-ready clock. On this board it is
generated on the **main board** by a 4.096 MHz oscillator feeding a 74HC4060
divider, giving 4 kHz on Q10, which reaches the sensor through the FPC as
`ADIS_SYNC`. The MCU does not drive this signal; it is declared as a sync input
in the hwdef.
