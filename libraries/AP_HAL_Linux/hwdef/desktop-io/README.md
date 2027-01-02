# desktop-io: ArduPilot on an x86 PC with real peripherals

Not a flight board. `desktop-io` runs an ArduPilot vehicle natively on a
Linux PC and talks to real sensors and other peripherals through a USB I/O
bridge (DLN2 protocol: `spidev`, `i2c-dev`, IIO ADC, CDC-ACM serial), for
example the STM32U5 USB IO bridge or a Pico USB I/O board. Use it to bring
up and debug drivers and devices without a flight controller.

![desktop-io setup](desktop-io.svg)

It builds on the `linux` board and adds:

| Feature | How |
|---|---|
| Stable bus mapping | `HAL_LINUX_DEVICE_PATHS` / `--bus-path` map logical buses to paths (glob allowed), e.g. `spi0.0=/dev/dln2/spidev-*` |
| No host buses | `HAL_LINUX_DEVICE_PATHS_STRICT 1`: unmapped buses are never opened, so ArduPilot does not touch the PC's SMBus/DDC adapters |
| Missing adapter | a mapped bus that is absent fails the probe instead of a panic; the vehicle boots and reports `Config Error` over MAVLink |
| ADC | `AnalogIn_IIO` finds the IIO device by name (`dln2-adc`) and scales with its `scale` attribute; pin N = `in_voltageN_raw` |
| CAN | `can0=can0` maps CAN bus 1 to a SocketCAN interface (PCAN-USB FD, gs_usb, ...); the interface must be up |
| Normal user | runs without root; without `CAP_SYS_NICE` it prints a warning and runs without realtime scheduling |

## Build and run

```bash
./waf configure --board desktop-io
./waf copter
Tools/scripts/desktop-io/run.sh            # [-s SERIAL] [-v copter|plane|rover|sub]
Tools/scripts/desktop-io/check.py          # second terminal: sensor report over MAVLink
```

`run.sh` picks the bridge under `/dev/dln2` (or the one given with `-s`),
maps SPI/I2C to it, uses its `uart0` as SERIAL3 (GPS) and sends MAVLink to
UDP 127.0.0.1:14550 (QGroundControl, MAVProxy). Eeprom and logs go to
`./desktop-io-state`. The user needs the `plugdev` and `dialout` groups and
the bridge's udev rule.

## Sensors in hwdef.dat

The default set matches the ADA Pilot carrier on the bridge:

| Device | Bus | hwdef |
|---|---|---|
| ICM-42670-P IMU | SPI 0.0, 8 MHz | `IMU Invensensev3 SPI:icm42670` |
| DPS310 baro | I2C 0, 0x77 | `BARO DPS310 I2C:0:0x77` |
| BMM150 compass | I2C 0, 0x10 | `COMPASS BMM150 I2C:0:0x10` |
| SAM-M8Q GPS | uart0 | `--serial3` (run.sh) |
| ADC ch0..7 | IIO `dln2-adc` | `BATT_VOLT_PIN` etc. |
| CAN devices | SocketCAN `can0` | `CAN_P1_DRIVER 1`, `CAN_D1_PROTOCOL 1` (DroneCAN) |

Bring the CAN interface up once with root, at the bus bitrate
(`CAN_P1_BITRATE`):

```bash
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
```

For another device, add its `LINUX_SPIDEV`/`IMU`/`BARO`/`COMPASS` line, or
use an `--extra-hwdef`. Sensor rotations are not verified (all
`ROTATION_NONE`).

## Limits

- Timing goes through USB: each SPI/I2C transaction is one USB exchange
  (~80-330 us measured). Loop rate is 400 Hz without realtime scheduling.
- No GPIO, PWM or RC input drivers for the bridge.
- `dln2-adc` reports `scale` in volts per LSB instead of the IIO
  millivolts; the board sets `AP_HAL_LINUX_ANALOGIN_IIO_SCALE_UNIT 1.0f`.
