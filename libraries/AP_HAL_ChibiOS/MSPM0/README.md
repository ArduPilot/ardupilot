# Experimental MSPM0G3519 ChibiOS/RT AP_Periph

This port builds the repository ChibiOS/RT ARMv6-M kernel, OSAL and portable
HAL with Waf. Native drivers live in port/ and use TI DriverLib for register
access. The MSPM0 board family selects the existing peripheral build options,
TI startup, flash layout and image packaging. This is a board-specific port.
The prototype ID 49000 is shared with the FreeRTOS build. Use filenames to
distinguish images, and test on a separate board. An update replaces the app.

| ChibiOS subsystem | MSPM0G3519 hardware and scope |
|---|---|
| SD1 | M9N TX to PA11 (UART0 RX, DMA channel 0), PA8 to M9N RX (UART1 TX), PA10 to XDS110, 230400 8N1 |
| I2CD2 | I2C2 PC2 SCL, PC3 SDA, bounded polling with IRQs enabled |
| CAND1 | MCAN0 PA26 TX, PA27 RX, PB16 standby, classic extended data frames |
| PAL | Board GPIO modes for PA0 LED and CAN control pins |
| ST | SysTick 1 kHz, TIMG12 for microsecond timestamps |
| WDGD1 | WWDT0, 18-bit period, cannot be stopped once running |
| EFLD1 | Six 5 KiB journal slots from 0x78000 to 0x7F7FF, async sector erase |

Image staging and the bare-metal loader use the shared raw flash primitives.
The loader starts the application at 0x8000. Bulk parameter erase is disabled.
The port does not implement unrelated peripherals or STM32 clock configuration.

Set MSPM0_SDK to the TI MSPM0 SDK 2.11.00.07 root and put Arm GNU Toolchain 13.3.Rel1 on PATH. Initialize the ArduPilot submodules before building.

    bash libraries/AP_HAL_ChibiOS/MSPM0/rebuild.sh

Find the native images in build-native/LP-MSPM0G3519-periph-ChibiOS/firmware.
The script also runs the EFL tests and the simulated DroneCAN bootloader peer.

Main runs AP_Periph at NORMALPRIO on a 6144-byte PSP. The kernel adds its
idle thread with 512 bytes plus port overhead. MSP has a 2048-byte reserve.
SysTick drives a 1 kHz tick. PendSV handles context switching so NMI remains
available for flash ECC errors. CAN and UART use the ChibiOS IRQ prologue and epilogue at the SysTick
priority. The DMA wrap interrupt stays independent of kernel calls.
The local source wrappers compile the repository's ChibiOS kernel with Waf.

Run the host EFL tests from the checkout with
`bash libraries/AP_HAL_ChibiOS/MSPM0/tests/check_native.sh`.
They link the portable ChibiOS EFL implementation and the MSPM0 LLD to
simulated flash and single-threaded locks.

On a spare board, verify heartbeats and the ChibiOS stack and overflow report
every 10 seconds, M9N Fix2, BMM350 magnetic field messages and compass identity across reboots.
Stress parameter saves and I2C disconnect recovery under CAN load, record
minimum free stack and rx_overflow, and test watchdog and update recovery.
Runtime operation has not been validated on hardware.

## CAN startup and GPS diagnostics

PA0 toggles every 100 ms while CAN initialization fails, every 500 ms after
controller startup. This does not prove bus traffic or node allocation.
Retries use the configured bitrate once per second. A recovered node reports
the failure count and most recent cause at the first eligible diagnostic
interval. A missing 40 MHz clock or unsupported bitrate still needs correction.

After node allocation, outside firmware updates, inspect DroneCAN debug logs
every 10 seconds. GPS UART overrun counts observed hardware overrun flags.
DMA overrun counts detected ring overwrite events. DMA unstable counts failed
producer snapshots. These are events, not byte counts. Counters persist through
baud changes and reset on reboot. A counter change raises a warning. CAN
rx_overflow remains separate. GPS timestamps use the last observed DMA head
and both unread queues at 10 bits per byte.

## Shared I2C2 magnetometers

Connect both sensors in parallel on PC3 (SDA) and PC2 (SCL) with a common
ground and pull-ups to the board logic supply. Keep the existing pull-ups
if the modules already provide suitable ones. Use I2C mode on both devices.
The application hwdef enables both drivers. The bootloader uses only CAN.

| Sensor | 7-bit address | MagneticFieldStrength2 sensor ID |
| --- | --- | --- |
| IIS2MDC | 0x1E | 0 |
| BMM350 | 0x14 / 0x15 / 0x16 / 0x17 | 1 / 2 / 3 / 4 respectively |

The native port supports two simultaneous compasses. The BMM350 probe
range follows this checkout's driver. Check the actual module strap.
The first sensor discovered does not determine its published ID.
The USB report lists address, model and X/Y/Z in milligauss or a stale
indicator. Each healthy compass publishes at up to 10 Hz on node 42.
Verify sensor orientation and calibration separately before flight.

### Bench verification

1. Boot with the IIS2MDC alone and confirm ID 0.
2. Boot with the BMM350 alone and confirm the ID for its address.
3. Boot with both, rotate the board, and check both vectors in the USB
   monitor and on the receiving CAN interface. Confirm Fix2 continues.
4. Repeat with one sensor absent. Check that its data is not repeated
   and that the remaining sensor retains its ID.

## BMM350 automatic recovery

With the compass enabled, each free address on I2C2 (0x14 through 0x17)
is checked approximately every two seconds while a compass slot is free.
The probe verifies chip ID before reset. A registered device keeps its ID
and callback. Three consecutive read failures or an unexpected suspend
state trigger in-place recovery. Failed recovery attempts wait one second.
The reset, OTP and PMU sequence runs in stages between GPS and CAN work.
No compass messages are generated from the recovery transactions.

Bench checks: boot without the sensor, restore it, watch for fresh
MagneticFieldStrength2 samples, then power-cycle the compass while monitoring
Fix2 and CAN counters. Check for the same sensor ID after reconnection.

Both initially detected and late BMM350 devices request a 1 ms I2C transfer
timeout. This is per transaction. Recovery uses no transfer retries, while
initial startup still has boot retries. PMU status bit 4 rejects an illegal
command. Recovery polls a busy PMU up to five times, at least 1 ms apart,
before backing off. Discovery checks actual registrations and backend capacity
even when the only sensor present has saved priority 2.

## Newlib console

The native application links syscalls.c with Newlib Nano. Standard output
and standard error share a 512-byte circular RAM log. For debugger inspection
pause the target, read mspm0_stdio_head and mspm0_stdio_log, and use the
low nine bits of the head as the next write position. Output wraps and
is lost on reset. No diagnostics are sent through the GPS UART. Standard
input returns EOF. These character streams are non-seekable and have no
terminal controls. Only the main thread should call stdio.

The firmware has a single process (PID 1). Signal 0 checks its presence.
Abort, termination and kill enter the existing panic path. Other signals
are unsupported. The application produces AP_Periph.map in its build
directory. Run bash libraries/AP_HAL_ChibiOS/MSPM0/tests/check_native.sh
to exercise the host-side descriptor, log and signal tests.
