# STM32F407 Discovery (STM32F407G-DISC1)

Development target for the ST STM32F407G-DISC1 board (formerly
STM32F4DISCOVERY). It is intended for working on the ArduPilot bootloader
and ChibiOS HAL on cheap, easily recoverable hardware. The board has no IMU or
barometer supported by ArduPilot, so the firmware expects external breakouts:
an ICM-20948 IMU (with its AK09916 compass) on SPI2, a BMP280 barometer on
SPI1 and a u-blox GPS on SERIAL2. Without the sensors the firmware boots to a
config error (`Baro: unable to initialise driver` on a bare board, because
Copter initialises the barometer before the IMU; `INS: unable to initialise
driver` if only the BMP280 is connected), but USB and MAVLink still work.

## Hardware summary

- MCU: STM32F407VGT6, 168 MHz, 1024 KB flash, 192 KB RAM
- 8 MHz HSE crystal
- On-board ST-LINK/V2 (mini-USB CN1) for SWD flashing and debugging
- USB OTG FS on micro-USB CN5 (PA11/PA12, VBUS on PA9)
- LEDs (active high): LD4 green PD12, LD3 orange PD13, LD5 red PD14, LD6 blue PD15
- B1 user button on PA0 (active high), B2 is reset

## Flash layout

| Region      | Address      | Size   | Sectors |
|-------------|--------------|--------|---------|
| Bootloader  | `0x08000000` | 32 KB  | 0-1     |
| Parameters  | `0x08008000` | 32 KB  | 2-3     |
| Application | `0x08010000` | 960 KB | 4-11    |

## Pinout

| Function          | Pins                      |
|-------------------|---------------------------|
| SERIAL0           | USB (CN5)                 |
| SERIAL1 (USART2)  | PA2 TX, PA3 RX            |
| SERIAL2 (USART3)  | PD8 TX, PD9 RX            |
| PWM 1-4 (TIM1)    | PE9, PE11, PE13, PE14     |
| Battery voltage   | PC1 (ADC pin 11)          |
| Battery current   | PC2 (ADC pin 12)          |
| SPI1 (baro)       | PA5 SCK, PA6 MISO, PA7 MOSI |
| BMP280 CS         | PC4                       |
| SPI2 (IMU)        | PB13 SCK, PB14 MISO, PB15 MOSI |
| ICM-20948 CS      | PB12                      |

SPI1 is shared with the on-board LIS3DSH, which is not used; its chip select
PE3 is held high. I2C1 (PB6/PB9) is not used because the on-board CS43L22
audio DAC sits on it.

## External sensors

![STM32F407Discovery wiring](STM32F407Discovery_wiring.png)

The IMU and barometer are powered from the board's 3V pin; a NEO-6M style
GPS module is powered from 5V (it has its own regulator). All use 3.3 V logic.
The ICM-20948 is clocked at up to 4 MHz because the breakout is on flying
leads. SERIAL2 defaults to GPS at 38400 baud and ArduPilot reconfigures a
u-blox receiver automatically. For a module that only streams NMEA at 9600
baud, set `GPS1_TYPE=5` and `SERIAL2_BAUD=9`; ArduPilot then reports it as
unhealthy until it sends at least 5 Hz.

| Sensor pin                 | Board pin | Function     |
|----------------------------|-----------|--------------|
| ICM-20948 SCL (SPI SCK)    | PB13      | SPI2_SCK     |
| ICM-20948 DO (SPI SDO)     | PB14      | SPI2_MISO    |
| ICM-20948 SDA (SPI SDI)    | PB15      | SPI2_MOSI    |
| ICM-20948 CS               | PB12      | chip select  |
| BMP280 SCK/SCL             | PA5       | SPI1_SCK     |
| BMP280 SDO                 | PA6       | SPI1_MISO    |
| BMP280 SDI/SDA             | PA7       | SPI1_MOSI    |
| BMP280 CSB                 | PC4       | chip select  |
| GPS TX                     | PD9       | USART3_RX    |
| GPS RX                     | PD8       | USART3_TX    |

The bootloader listens on USB and on USART2 (PA2/PA3) at 115200 baud.

## LED meaning

| LED              | State                       | Meaning                                       |
|------------------|-----------------------------|-----------------------------------------------|
| LD6 blue         | Fast blink (toggles every 50 ms) | Bootloader running, waiting for an upload |
| LD4 green        | Flicker                     | Bootloader protocol activity                  |
| Red/green/blue   | ArduPilot notify patterns   | Application is running                        |

## Boot behaviour

This board has no CAN and the firmware signature check
(`AP_CHECK_FIRMWARE_ENABLED`) is off, so the bootloader decides as follows:

| Reset cause                                   | Bootloader behaviour                          |
|-----------------------------------------------|-----------------------------------------------|
| Power-on or B2 reset                          | Waits about 5 s for an upload, then starts the application |
| Reboot requested by the application           | Starts the application immediately            |
| Reboot to bootloader (MAVLink or uploader)    | Stays in the bootloader until an upload       |
| B1 held during reset                          | Stays in the bootloader until an upload       |
| No application in flash                       | Stays in the bootloader                       |

## Building

From the repository root:

```sh
# bootloader: writes Tools/bootloaders/STM32F407Discovery_bl.{bin,hex,elf}
Tools/scripts/build_bootloaders.py STM32F407Discovery

# firmware: writes build/STM32F407Discovery/bin/arducopter{.apj,.bin,_with_bl.hex}
./waf configure --board STM32F407Discovery
./waf copter
```

The firmware build embeds `Tools/bootloaders/STM32F407Discovery_bl.bin`, so
build the bootloader first if you have changed it.

## Testing the bootloader

### 1. Flash the bootloader over SWD

Connect the mini-USB (CN1, ST-LINK). Erase the whole chip so that no
application is present, then write the bootloader at `0x08000000`. Use any
one of these tools:

```sh
# STM32CubeProgrammer
STM32_Programmer_CLI -c port=SWD -e all -w Tools/bootloaders/STM32F407Discovery_bl.bin 0x08000000 -v -rst

# OpenOCD
openocd -f board/stm32f4discovery.cfg \
  -c "init; reset halt; flash erase_sector 0 0 last" \
  -c "program Tools/bootloaders/STM32F407Discovery_bl.hex verify reset exit"

# stlink tools
st-flash erase
st-flash --reset write Tools/bootloaders/STM32F407Discovery_bl.bin 0x08000000
```

Expected: LD6 (blue) blinks fast and keeps blinking, because there is no
application to start.

### 2. Check USB enumeration

Connect the micro-USB (CN5) to the PC. The board should enumerate as a CDC
serial port with the product string `STM32F407Discovery-BL`.

- Linux: `ls /dev/serial/by-id/` shows `usb-ArduPilot_STM32F407Discovery-BL_...`
- Windows: a new COM port appears in Device Manager
- WSL: attach the device first with `usbipd attach --wsl --busid <id>`, or run
  the uploader from Windows Python against the COM port

### 3. Identify the board through the bootloader protocol

```sh
Tools/scripts/uploader.py --identify --port /dev/serial/by-id/usb-ArduPilot_STM32F407Discovery-BL*
```

Expected: board ID `99` (`TARGET_HW_PX4_DISCOVERY_V1`), bootloader protocol
revision and a flash size of 960 KB available for the application.

### 4. Upload firmware through the bootloader

```sh
Tools/scripts/uploader.py build/STM32F407Discovery/bin/arducopter.apj
# or, equivalently
./waf copter --upload
```

Expected: erase, program and verify complete, then the bootloader jumps to the
application. The USB port re-enumerates as `STM32F407Discovery` (no `-BL`)
and MAVLink heartbeats are visible, for example with
`mavproxy.py --master /dev/serial/by-id/usb-ArduPilot_STM32F407Discovery_*`.
A `Baro: unable to initialise driver` message is expected on a bare board (the
barometer is initialised first), and `INS: unable to initialise driver` if
the BMP280 is connected but the IMU is not.

Mission Planner's "Load custom firmware" with the `.apj` file exercises the
same path.

### 5. Re-enter the bootloader

Test each entry path. In each case the blue LED should blink fast and the
port should show up as `STM32F407Discovery-BL` again.

- **MAVLink reboot:** run the uploader again while the application is
  running; it sends `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with param1 = 3. From
  MAVProxy, `reboot bootloader` does the same.
- **User button:** hold B1 (blue) and press B2 (black reset). The bootloader
  waits indefinitely instead of starting the application.
- **Plain reset:** with a valid application, B2 alone should give about 5 s
  of fast blinking, then the application starts. A normal `reboot` from
  MAVProxy should start the application without that wait.

### 6. Negative tests

- **Invalid application:** erase only the application area and reset. The
  bootloader must not jump to it; LD6 keeps blinking fast and the port stays
  `STM32F407Discovery-BL`:

  ```sh
  STM32_Programmer_CLI -c port=SWD -e [4 11] -rst
  # or, with stlink 1.7.0 or later
  st-flash erase 0x08010000 0xF0000
  ```

- **Wrong board ID:** upload an `.apj` built for another board. The uploader
  must refuse with a board ID mismatch unless `--force` is given.
- **Interrupted upload:** unplug USB in the middle of an upload, reconnect,
  and confirm the bootloader stays active and accepts a new upload. The
  bootloader writes the first words of the image only once the upload
  completes, so a partial image is never started.

### 7. Serial (USART2) path

Connect a 3.3 V USB-serial adapter: adapter RX to PA2, adapter TX to PA3, GND
to GND. Hold B1 while pressing reset, then:

```sh
Tools/scripts/uploader.py --port /dev/ttyUSB0 --baud-bootloader 115200 \
  build/STM32F407Discovery/bin/arducopter.apj
```

### 8. Updating the bootloader from the application

The application carries a copy of the bootloader in ROMFS. With the
application running, `flashbootloader` in MAVProxy (which sends
`MAV_CMD_FLASH_BOOTLOADER`) rewrites sector 0 (the 15.7 KB bootloader fits in
the first 16 KB sector). If the ROMFS copy is identical to the installed
bootloader, as it is when the application comes from the same build as step 1,
it only reports "Bootloader up-to-date" and erases nothing. A real rewrite test
needs an application built with a different bootloader. Reboot and repeat
steps 3 and 5. If this goes wrong the board is recovered by repeating step 1
over SWD.

### 9. Debugging with GDB

```sh
openocd -f board/stm32f4discovery.cfg
# in a second terminal
arm-none-eabi-gdb Tools/bootloaders/STM32F407Discovery_bl.elf \
  -ex "target extended-remote :3333" -ex "monitor reset halt"
```

Useful breakpoints are `main`, `jump_to_app` and `bootloader`.
