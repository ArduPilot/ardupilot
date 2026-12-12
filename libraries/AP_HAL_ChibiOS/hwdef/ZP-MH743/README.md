# ZP-MH743 Flight Controller

The ZP-MH743 is a flight controller designed and manufactured by ZettaTree. It provides dual IMUs, an onboard compass, an analog OSD, MicroSD logging, eight UARTs, a CAN interface and an onboard Bluetooth telemetry module in a 30.5 x 30.5 mm mounting footprint.

## Features

- STM32H743VIH6 microcontroller, Cortex-M7, 400 MHz, 2 MB flash, 1 MB RAM
- BMI088 and BMI270 IMUs
- SPA06 barometer
- QMC5883P compass
- AT7456E analog OSD and MSP DisplayPort support
- MicroSD card slot for logging (SDMMC1)
- 8 UARTs, including one RX-only ESC telemetry input and an onboard Bluetooth module
- 10 motor/servo outputs and an additional LED/PWM output
- 1 external I2C bus, 1 CAN interface, and SWD debugging
- 4 GPIO pads (IO1-IO4) for relays, camera triggers or Lua scripts, plus RSSI and airspeed inputs (expansion provisions, unused by default)
- USB Type-C connector
- Integrated Bluetooth telemetry module
- 2-8S battery input, 6-36 V
- 5 V / 3 A BEC and a 9 V / 3 A BEC
- 30.5 x 30.5 mm mounting pattern with 4 mm holes
- Dimensions: 40.1 x 40.1 mm

## Pinout

The board is double-sided. Component side (front):

![ZP-MH743 front side connector pinout](ZP-MH743_Pinout_Front.webp)

Solder side (back):

![ZP-MH743 back side connector pinout](ZP-MH743_Pinout_Back.webp)

Connector orientation and pin order are shown in the images above. The front side carries the receiver, TELEM1, UART4, UART5, ESC, LED/buzzer, VTX and SWD connectors; the back side carries the GPS, I2C, CAN, FPV camera and DJI O3/O4 connectors, the microSD slot and the USB Type-C connector.

Four pads labelled G, P, N and V sit between the TELEM1 and SBUS&SRFS connectors, marked `BLE-USB` in the pinout. They are factory test points for programming the Bluetooth module through its own USB interface, not the flight controller's USB port: G and V are ground and VCC, and P and N are USB D+ and D-. No connector is fitted and they are not used in flight.

The GPS connector and the separate I2C connector share I2C1, so only one of them should be used for a given I2C device. The DJI O3/O4 connector's SBUS pin is connected to the UART6 receiver input; do not connect a second receiver output to this signal at the same time.

The FPV camera, DJI O3/O4 and VTX connectors use the 9 V rail. The receiver, GPS, TELEM1, I2C and CAN connectors use the 5 V rail. Check the voltage requirements of each peripheral before connecting it.

## Wiring Examples

![ZP-MH743 peripheral wiring examples](ZP-MH743_Wiring_Ports.webp)

Receiver, telemetry radio, optical flow, GPS, VTX and companion computer examples are shown above; each UART must be configured for the connected device.

![ZP-MH743 power and video wiring examples](ZP-MH743_Wiring_Power.webp)

The power and video example shows the FPV camera, the DJI O3/O4 air unit, the GPS, the CAN connector and the I2C connector.

## UART Mapping

| ArduPilot port | Hardware port | Default function | Notes |
| --- | --- | --- | --- |
| SERIAL0 | USB | MAVLink2 | USB Type-C |
| SERIAL1 | USART1 | MAVLink2 | TX1/RX1, TELEM1 connector (labelled Onboard AI in the pinout), 57600 baud |
| SERIAL2 | USART2 | MSP DisplayPort | TX2/RX2, DJI O3/O4 connector; TX2 also on the VTX connector |
| SERIAL3 | USART3 | GPS | TX3/RX3, GPS connector |
| SERIAL4 | UART4 | MAVLink2 | TX4/RX4, optical flow / rangefinder; set the baud for the connected device |
| SERIAL5 | UART5 | MAVLink2 | TX5/RX5, telemetry radio connector |
| SERIAL6 | USART6 | RC input | TX6/RX6, receiver connector |
| SERIAL7 | UART7 | ESC telemetry | RX7 only, ESC connector |
| SERIAL8 | UART8 | MAVLink2 | Onboard Bluetooth module, 115200 baud |

All eight hardware UARTs have both TX and RX DMA enabled; only the RX signal of UART7 is available on a connector, and UART8 is dedicated to the onboard Bluetooth module. USB and USART1 are also enabled in the bootloader.

## RC Input

USART6 is the default receiver port (`SERIAL6_PROTOCOL = 23`). PPM input is not supported by this configuration.

- SBUS, DSM, and SRXL receivers connect to RX6.
- CRSF/ELRS receivers connect receiver TX to RX6 and receiver RX to TX6, providing RC input and telemetry.
- FPort receivers connect to TX6. Configure the serial options for the receiver as described in the [FPort documentation](https://ardupilot.org/copter/docs/common-FPort-receivers.html).
- SRXL2 receivers connect to TX6 and require `SERIAL6_OPTIONS = 4`.

Other available UARTs can be configured for serial RC input. See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for protocol-specific settings.

## PWM Output

There are 10 motor/servo outputs, M1 through M10, and an additional output on the LED connector, mapped to SERVO11. The header silk-screened `6 5 4 3 2 1 V G` carries M5 to M10 (pin 6 is M10, pin 1 is M5), and the header silk-screened `C R 4 3 2 1 V G` carries M1 to M4 (pin 4 is M4, pin 1 is M1) together with the current-sense input (C) and the ESC telemetry input (R). Check the silkscreen next to each header before wiring.

**The V pins on both ESC headers carry battery voltage, not 5 V.** They are the main battery input of the board and also feed the onboard voltage divider, so never connect 5 V-only peripherals to them.

M1-M10 support DShot and bidirectional DShot. Outputs sharing a timer must use the same output protocol and compatible rates.

The default frame type is BetaFlightX (`FRAME_TYPE = 12`), so the ESC headers are laid out for Betaflight motor order: M1 rear right, M2 front right, M3 rear left, M4 front left. An ESC wired in that order can be connected directly. Set `FRAME_TYPE = 1` for the ArduPilot X order.

| Timer group | Outputs |
| --- | --- |
| TIM1 | M1, M2, M3, M4 |
| TIM3 | M5, M6 |
| TIM4 | M7, M8, LED/SERVO11 |
| TIM15 | M9, M10 |

The serial LED strip output is enabled by default (`SERVO11_FUNCTION = 120` in `defaults.parm`, `DEFAULT_NTF_LED_TYPES = 455` in the hwdef). SERVO11 shares TIM4 with M7 and M8; enabling the serial LED switches the whole TIM4 group to LED mode, so neither M7 nor M8 can drive a motor while the LED output is enabled. A frame that needs either of them must set `SERVO11_FUNCTION = 0` and reboot.

## OSD Support

The onboard AT7456E analog OSD is enabled by default (`OSD_TYPE = 1`). The FPV camera connector provides 9 V, GND and VIDEO_IN; its video passes through the analog OSD to the VTX connector. TX2 is also present on the VTX connector for analog VTX control. This signal shares SERIAL2 with the DJI O3/O4 connector, so choose either DisplayPort OSD or analog VTX serial control. For an analog VTX using SmartAudio or Tramp, set `SERIAL2_PROTOCOL` to 37 (SmartAudio) or 44 (Tramp).

MSP DisplayPort OSD is pre-configured on SERIAL2 at the DJI O3/O4 connector (`SERIAL2_PROTOCOL = 42`), and `OSD_TYPE2 = 5` is set in `defaults.parm` so DisplayPort OSD works without further configuration. When changing SERIAL2 to analog VTX control, set `OSD_TYPE2 = 0` at the same time to avoid a pre-arm failure.

## Battery Monitoring

Battery voltage is measured onboard with a 1:21 divider. The current-sensor signal is supplied by the ESC through the ESC connector. The default parameters are:

| Parameter | Default |
| --- | --- |
| BATT_MONITOR | 4 |
| BATT_VOLT_PIN | 10 |
| BATT_CURR_PIN | 11 |
| BATT_VOLT_MULT | 21.12 |
| BATT_AMP_PERVLT | 40.2 |

Calibrate the voltage reading against a meter and adjust the current scale for the connected ESC.

## RSSI

The RSSI pad can be used for analog RSSI input. `RSSI_ANA_PIN` defaults to 8; set `RSSI_TYPE` to 1 to use it. Set `RSSI_TYPE` to 3 instead if the RC protocol provides RSSI data.

## Analog Airspeed

The AIRS pad can be used for an analog airspeed sensor. Set `ARSPD_TYPE` to 2 and `ARSPD_PIN` to 4 to use it. The AIRS pad has no voltage divider, so it accepts 0–3.3 V only; do not connect a 5 V-output analog airspeed sensor directly.

## Compass

The ZP-MH743 has a built-in QMC5883P compass on the internal I2C bus, mounted rotated 270 degrees. Due to potential interference from the power electronics, the autopilot is usually used with an external compass as part of a GPS/compass combination, connected to SDA/SCL on the GPS or I2C connector.

## CAN

The CAN connector provides CANH, CANL, 5 V and GND. DroneCAN is not enabled by default; set `CAN_P1_DRIVER = 1` and reboot to use DroneCAN peripherals. See the [DroneCAN documentation](https://ardupilot.org/copter/docs/common-uavcan-setup-advanced.html).

## Bluetooth

The onboard Bluetooth module is connected to UART8 (`SERIAL8`). Its defaults are MAVLink2 at 115200 baud. Use a compatible ground station or a Bluetooth-capable app to connect to the module. UART8 is not available on a connector. The module's USB programming pads are factory test points (see Pinout above) and are not used for normal operation.

## GPIOs

| Output | ArduPilot GPIO |
| --- | --- |
| M1-M10 | 50-59 respectively |
| LED/SERVO11 | 60 |
| Buzzer | 61 |
| IO1-IO4 | 81-84 respectively |

The IO1-IO4 pads can drive relays, camera triggers or Lua scripts. IO1-IO4, RSSI and AIRS are provided as hardware expansion and redundancy provisions and are not used by the default configuration. PWM outputs can be configured as GPIOs where required. See [GPIOs](https://ardupilot.org/copter/docs/common-gpios.html).

## Firmware

Firmware for the ZP-MH743 is available from the [ArduPilot Firmware Server](https://firmware.ardupilot.org) under the `ZP-MH743` target.

## Loading Firmware

The board is supplied with an ArduPilot-compatible bootloader. Use an ArduPilot ground station such as Mission Planner to load or update the vehicle's `.apj` firmware file.

If recovery is needed, disconnect power, hold BOOT, and connect USB to enter STM32 DFU mode. Use STM32CubeProgrammer to load the vehicle's `*_with_bl.hex` file, which includes both the ArduPilot bootloader and firmware, then power-cycle the board. Subsequent updates can use `.apj` files through a ground station.

See [Loading Firmware onto Boards without an ArduPilot Compatible Bootloader](https://ardupilot.org/copter/docs/common-loading-firmware-onto-chibios-only-boards.html) for details.

## Where to Buy

The ZP-MH743 is available directly from ZettaTree: [ZP-MH743 flight controller](https://item.taobao.com/item.htm?id=1104793053568&skuId=6328568163799).
