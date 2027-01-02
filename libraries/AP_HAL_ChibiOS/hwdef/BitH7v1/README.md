# BitH7v1 Flight Controller

The **BitH7v1** is a flight controller from [REBIT DIGITAL](https://www.rebit.com.tw/uav/) designed around the **STM32H743VIT6** microcontroller with a standard **30.5 x 30.5 mm** mounting pattern. It supports **2S–6S (6–27 V)** battery input, integrated **5V/3A** and **9V/3A** BEC outputs, dual redundant IMUs, and up to 10 PWM outputs.

## Key Specifications

* **MCU:** STM32H743VIT6, 480 MHz, 1 MB RAM, 2 MB Flash
* **IMUs:** Dual redundant sensors — **BMI270** and **BMI088**
* **Barometer:** **BMP581**
* **Compass:** **IST8310**
* **Interfaces:**
  * 7x UART (`UART1`, `UART2`, `UART3`, `UART4`, `UART6`, `UART7`, `UART8`)
  * 10x PWM outputs (`M1`–`M10`)
  * 1x I2C (`I2C1` external connector)
  * 1x SPI (`SPI1` external connector)
  * 1x CAN (`FDCAN`)
  * 1x SWD debug port (`SWDIO` / `SWCLK`)
  * 1x USB Type-C connector
  * 1x MicroSD card slot for flight data logging and Lua scripts
  * 1x Buzzer and LEDs (`RED`, `BLUE`, `GREEN`, `EXT`)
  * 1x `BOOT` button
* **Power & Battery Monitoring:**
  * Input voltage: 2–6S LiPo (6–27 V)
  * BEC outputs: 5V / 3A and 9V / 3A
  * Onboard voltage sensor (up to 6S LiPo) + external current sensor connection via ESC connector
* **Physical:**
  * Mounting: 30.5 x 30.5 mm (4 mm)
  * Dimensions: 36 x 36 x 8 mm
  * Weight: 10 g

## Where to Buy

Contact [REBIT DIGITAL](https://www.rebit.com.tw/uav/) for availability, purchasing, and sales inquiries.

## UART Mapping

|Port    | UART  |Protocol      |TX DMA |RX DMA |Notes                                       |
|--------|-------|--------------|-------|-------|--------------------------------------------|
|SERIAL0 | USB   | MAVLink2     |  ✘    |   ✘   |                                            |
|SERIAL1 | UART1 | MAVLink2     |  ✔    |   ✔   | TELEM1                                     |
|SERIAL2 | UART2 | DisplayPort  |  ✔    |   ✔   | UART2 connector and Air Unit connector  |
|SERIAL3 | UART3 | GPS          |  ✔    |   ✔   |                                            |
|SERIAL4 | UART4 | MAVLink2     |  ✔    |   ✔   | TELEM2                                     |
|SERIAL5 | UART8 | None         |  ✔    |   ✔   |                                            |
|SERIAL6 | UART6 | RCIN         |  ✔    |   ✔   | RX6 is also tied to the SBUS pin           |
|SERIAL7 | UART7 | ESC Telemetry|  ✘    |   ✔   | RX7 only, on the ESC connector             |

`Tx2` and `Rx2` are present on both the `UART2` connector and the Air Unit connector, so only one of them can be used at a time.

## RC Input

RC input is on UART6 (SERIAL6) by default and supports all ArduPilot RC protocols except PPM. The SBUS pin on the Air Unit connector is inverted and tied to RX6, so do not connect a receiver to RX6 if the SBUS pin is used.

* Unidirectional receivers connect to RX6.
* CRSF/ELRS receivers connect to both RX6 and TX6, and provide telemetry.

See [Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html) for other protocols and their setup.

## HD VTX Support

The Air Unit connector supports a DJI Air Unit / HD VTX. SERIAL2 defaults to DisplayPort and the DisplayPort OSD is enabled by default. Pin 1 of the connector is 9V and is always on when the board is powered by a battery, so be careful not to connect it to a peripheral requiring 5V.

Note: if `SERIAL2_PROTOCOL` is ever changed from DisplayPort, `OSD_TYPE` must be set to `0`.

## PWM Output

The BitH7v1 supports up to 10 PWM outputs. All outputs support PWM and DShot. M1-M8 support bi-directional DShot, but M7 and M8 only when M9 and M10 are not used.

The outputs are in 3 groups:

* M1, M2, M3 and M4 in group1
* M5 and M6 in group2
* M7, M8, M9 and M10 in group3

Outputs within the same group need to use the same output rate and protocol. If any output in a group uses DShot, then all outputs in the group need to use DShot.

## CAN

The CAN connector supports DroneCAN peripherals. Set `CAN_P1_DRIVER` to 1 and reboot to enable it.

## Compass

The BitH7v1 has a built-in compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## GPIOs

| GPIO Pin | Function / Output |
|----------|-------------------|
| 3        | `LED` (I/O port)    |
| 50–59    | `M1`–`M10`          |
| 60       | `BUZ`               |

The `LED` pin on the I/O port is a plain GPIO that nothing in the firmware drives by default, and it does not drive a NeoPixel chain automatically. You can map it to a GPIO function in ArduPilot parameters (such as relay or external switch control) to switch an external LED or load as needed.

## SPI

There is no device set up on `SPI1` in the `hwdef`, so nothing plugged in here will work with the standard firmware.

## Battery Monitoring

The board has an internal voltage sensor and a connection on the ESC connector for an external current sensor. The voltage sensor can handle up to 6S LiPo batteries.

The default battery parameters are:

* `BATT_MONITOR` = 4
* `BATT_VOLT_PIN` = 10
* `BATT_CURR_PIN` = 11
* `BATT_VOLT_MULT` = 21.12
* `BATT_AMP_PERVLT` = 40.2 (will need to be adjusted for whichever current sensor is attached)

## Pinout Reference

![BitH7v1-front.jpg](BitH7v1-front.jpg)

![BitH7v1-back.jpg](BitH7v1-back.jpg)

## Loading Firmware

Firmware for the BitH7v1 is available from [ArduPilot Firmware Server](https://firmware.ardupilot.org) under the `BitH7v1` target.

The board comes pre-installed with an ArduPilot compatible bootloader, allowing the loading of `*.apj` firmware files with any ArduPilot compatible ground station.
