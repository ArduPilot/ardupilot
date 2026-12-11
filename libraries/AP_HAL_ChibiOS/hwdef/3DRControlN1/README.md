# 3DR Control N1

The Control N1 is a flight controller produced by [3DR](https://store.3dr.com/control-n1/).

![3DR Control N1](control_n1.jpg)
![3DR Control N1 Bottom](control_n1_bottom.jpg)

The pad labelled EXP1 on the bottom side is an expansion port, reserved for future use.

## Features

- Processor - STM32H743 32-bit Arm Cortex-M7 core, double-precision FPU
- Sensors
  - 2x IIM42653 Accel, Gyro
  - AK09940A Magnetometer
  - DPS368 Barometer
- Power
  - External Power Supply
  - Logic level IO at 3.3V
- Interfaces
  - 12x PWM / IO
  - 4x GPIO
  - 7x UARTs (3x w/hardware flow control)
  - 2x CAN
  - 1x SPI (J200, available for user devices, not enabled in ArduPilot yet)
  - 2x I2C
  - uSD card socket/SDMMC broken out to Connectors
  - Serial Wire Debug (SWD)
- Memory
  - 1 MB Page EEPROM (not used by ArduPilot until Page EEPROM support is merged)
- Miscellaneous
  - Onboard 3 color LED (NeoPixel type)
  - Mini Buzzer
- Connectors
  - 2x Front DF40 30-pin plug type connector
  - 1x rear DF40 80-pin plug type connector.

### Physical parameters

- Weight: 2.7 g \| _0.095 oz_
- Width: 17.6 mm \| _0.69 in_
- Length: 28 mm \| _1.1 in_
- Height: 3.8 mm \| _0.15 in_

### 2D drawing

![CN1 2D](control_n1_2d_drawing.png)

A PDF version of the above with more details is available [here](https://vddwxegfxugwzpfnrrlp.supabase.co/storage/v1/object/public/Website-CDN/autopilot-img/cn1/ControlN1_2D-DWG.pdf)

## Changelog

### R0024A.2 Initial release

## Pinout

3DR Control N1 footprint needs 3 Hirose DF40 series connectors with the following characteristics:

| Reference | Pin count | Part number               |
| --------- | --------- | ------------------------- |
| J100      | 30        | DF40HC(3.5)-30DS-0.4V(51) |
| J200      | 30        | DF40HC(3.5)-30DS-0.4V(51) |
| J300      | 80        | DF40HC(3.5)-80DS-0.4V(51) |

The pinout for each connector is as follows:

### J100

| Group | Name      | Pin | Pin | Name       | Group |
| ----- | --------- | --- | --- | ---------- | ----- |
| -     | RESERVED  | 1   | 2   | USART2_TX  | SG1   |
| USB   | USB_HS_DM | 3   | 4   | USART2_RX  | SG1   |
| USB   | USB_HS_DP | 5   | 6   | USART2_CTS | SG1   |
| POWER | GND       | 7   | 8   | USART2_RTS | SG1   |
| SDMMC | SD_DET    | 9   | 10  | GND        | POWER |
| SDMMC | SDIO_D1   | 11  | 12  | UART4_TX   | SG2   |
| SDMMC | SDIO_D0   | 13  | 14  | UART4_RX   | SG2   |
| SDMMC | SDIO_CK   | 15  | 16  | UART4_CTS  | SG2   |
| POWER | GND       | 17  | 18  | UART4_RTS  | SG2   |
| SDMMC | SDIO_CMD  | 19  | 20  | GND        | POWER |
| SDMMC | SDIO_D3   | 21  | 22  | USART3_TX  | SG4   |
| SDMMC | SDIO_D2   | 23  | 24  | USART3_RX  | SG4   |
| POWER | GND       | 25  | 26  | GND        | POWER |
| MISC  | ALARM     | 27  | 28  | USART1_TX  | SG5   |
| POWER | GND       | 29  | 30  | USART1_RX  | SG5   |

### J200

| Group | Name      | Pin | Pin | Name      | Group |
| ----- | --------- | --- | --- | --------- | ----- |
| SWD   | SWCLK     | 1   | 2   | USART6_TX | SG6   |
| SWD   | SWDIO     | 3   | 4   | USART6_RX | SG6   |
| POWER | GND       | 5   | 6   | RESERVED  | -     |
| -     | AP_nRST   | 7   | 8   | RESERVED  | -     |
| -     | BOOT0     | 9   | 10  | GND       | POWER |
| POWER | GND       | 11  | 12  | RESERVED  | -     |
| FDCAN | FDCAN1_5V | 13  | 14  | RESERVED  | -     |
| FDCAN | FDCAN1_H  | 15  | 16  | GND       | POWER |
| FDCAN | FDCAN1_L  | 17  | 18  | ADDR_LED  | MISC  |
| POWER | GND       | 19  | 20  | RESERVED  | -     |
| -     | BRD_EN    | 21  | 22  | SPI_SCK   | SPI   |
| POWER | 5V_PWRIN1 | 23  | 24  | SPI_SDI   | SPI   |
| POWER | 5V_PWRIN1 | 25  | 26  | SPI_SDO   | SPI   |
| POWER | GND       | 27  | 28  | SPI_nCS   | SPI   |
| POWER | GND       | 29  | 30  | RESERVED  | -     |

### J300

| Group | Name      | Pin | Pin | Name       | Group |
| ----- | --------- | --- | --- | ---------- | ----- |
| POWER | GND       | 1   | 2   | GND        | POWER |
| FDCAN | FDCAN2_L  | 3   | 4   | GND        | POWER |
| FDCAN | FDCAN2_H  | 5   | 6   | 5V_PWRIN2  | POWER |
| FDCAN | FDCAN2_5V | 7   | 8   | 5V_PWRIN2  | POWER |
| POWER | GND       | 9   | 10  | 3V3_FC     | POWER |
| -     | RESERVED  | 11  | 12  | RESERVED   | -     |
| -     | RESERVED  | 13  | 14  | RESERVED   | -     |
| POWER | GND       | 15  | 16  | RESERVED   | -     |
| -     | RESERVED  | 17  | 18  | RESERVED   | -     |
| -     | RESERVED  | 19  | 20  | GND        | POWER |
| POWER | GND       | 21  | 22  | RESERVED   | -     |
| I2C   | I2C2_SDA  | 23  | 24  | RESERVED   | -     |
| I2C   | I2C2_SCL  | 25  | 26  | GND        | POWER |
| POWER | GND       | 27  | 28  | ADC1_INP10 | ADC   |
| I2C   | I2C1_SDA  | 29  | 30  | ADC1_INP18 | ADC   |
| I2C   | I2C1_SCL  | 31  | 32  | GND        | POWER |
| POWER | GND       | 33  | 34  | RESERVED   | -     |
| SG7   | UART8_RX  | 35  | 36  | RESERVED   | -     |
| SG7   | UART8_TX  | 37  | 38  | RESERVED   | -     |
| POWER | GND       | 39  | 40  | RESERVED   | -     |
| SG3   | UART7_RTS | 41  | 42  | GND        | POWER |
| SG3   | UART7_CTS | 43  | 44  | GP4        | GPIO  |
| SG3   | UART7_RX  | 45  | 46  | GP3        | GPIO  |
| SG3   | UART7_TX  | 47  | 48  | GP2        | GPIO  |
| -     | RESERVED  | 49  | 50  | GP1        | GPIO  |
| -     | RESERVED  | 51  | 52  | GND        | POWER |
| POWER | GND       | 53  | 54  | CH12       | GPIO  |
| -     | RESERVED  | 55  | 56  | CH11       | GPIO  |
| POWER | GND       | 57  | 58  | CH10       | GPIO  |
| -     | RESERVED  | 59  | 60  | CH9        | GPIO  |
| -     | RESERVED  | 61  | 62  | GND        | POWER |
| -     | RESERVED  | 63  | 64  | CH8        | GPIO  |
| POWER | GND       | 65  | 66  | CH7        | GPIO  |
| -     | RESERVED  | 67  | 68  | CH6        | GPIO  |
| POWER | GND       | 69  | 70  | CH5        | GPIO  |
| -     | RESERVED  | 71  | 72  | GND        | POWER |
| -     | RESERVED  | 73  | 74  | CH4        | GPIO  |
| POWER | GND       | 75  | 76  | CH3        | GPIO  |
| -     | RESERVED  | 77  | 78  | CH2        | GPIO  |
| -     | RESERVED  | 79  | 80  | CH1        | GPIO  |

## UART Mapping

| Port | UART   | Group | Protocol | TX DMA | RX DMA | Flow control |
| ---- | ------ | ----- | -------- | ------ | ------ | ------------ |
| 0    | USB    | -     | MAVLink2 | ✘      | ✘      | N/A          |
| 1    | USART2 | SG1   | MAVLink2 | ✔      | ✔      | ✔            |
| 2    | UART4  | SG2   | MAVLink2 | ✔      | ✔      | ✔            |
| 3    | UART8  | SG7   | GPS      | ✔      | ✔      | ✘            |
| 4    | USART3 | SG4   | GPS      | ✔      | ✔      | ✘            |
| 5    | USART6 | SG6   | RCIN     | ✔      | ✔      | ✘            |
| 6    | UART7  | SG3   | None     | ✔      | ✔      | ✔            |
| 7    | USART1 | SG5   | None     | ✘      | ✘      | ✘            |

USART1 (SERIAL7, SG5) is also the firmware debug console (`STDOUT_SERIAL SD1`). Boot and debug messages are printed on its TX pin at 115200 baud (8N1), so it should not be used to connect other serial devices.

## RC Input

RC input is configured by default on the USART6 port (SERIAL5, connector group SG6 on J200, pins USART6_TX and USART6_RX), which is intended for an ELRS receiver. `SERIAL5_PROTOCOL` defaults to 23 (RCIN), so any serial RC protocol supported by ArduPilot can be connected there. There is no dedicated timer RC input pin. See [RC systems](https://ardupilot.org/plane/docs/common-rc-systems.html) for the supported protocols.

## CAN

The Control N1 has 2 CAN FD buses:

| Bus  | Peripheral | Connector | Pins                                               |
| ---- | ---------- | --------- | -------------------------------------------------- |
| CAN1 | FDCAN1     | J200      | FDCAN1_H pin 15, FDCAN1_L pin 17, FDCAN1_5V pin 13 |
| CAN2 | FDCAN2     | J300      | FDCAN2_H pin 5, FDCAN2_L pin 3, FDCAN2_5V pin 7    |

DroneCAN is enabled on both buses by default. Each bus uses its own driver (`CAN_P1_DRIVER` = 1, `CAN_P2_DRIVER` = 2), so they are two separate DroneCAN networks.

## Analog Inputs

The Control N1 has 2 user ADC inputs:

- J300 pin 28 (ADC1_INP10, ADC1 channel 10) -> Battery Voltage
- J300 pin 30 (ADC1_INP18, ADC1 channel 18) -> Battery Current

And one internal ADC input:

- ADC1 Pin8 -> Vcc (5V)

## PWM Output

The Control N1 supports 13 PWM outputs, output 13 is defaulted to serial LED and not available otherwise.
Outputs 1-12 are Bidirectional DShot capable.

The PWM outputs are distributed in 4 groups:

- PWM 1-4 in group 1 (TIM1)
- PWM 5-8 in group 2 (TIM2)
- PWM 9-12 in group 3 (TIM4)
- PWM 13 (serial LED) in group 4 (TIM3)

Channels within the same group must use only one output rate. If any channel is using DShot or BiDirDShot the rest of the group will use the said output type.

## GPIOs

The Control N1 has 16 GPIO pins:

| Pin         | GPIO number |
| ----------- | ----------- |
| CH1 to CH12 | 50 to 61    |
| GP1 to GP4  | 62 to 65    |

GP1 to GP4 are named IO1 to IO4 in the firmware. They are outputs driven low at boot, until a relay or other GPIO function changes them.

GP2 and GP3 are PC15 and PC14, which cannot source current: use them for logic signals only, not to drive an LED or other load.

## Addressable LED

The RGB LED onboard is a WS2812B addressable type LED, connected to PWM channel 13 (TIM3_CH4).
The LED's **data out** pin is exposed as ADDR_LED, so it can be used for external addressable LEDs.

## Power Supply

This board requires a 5V, 500mA power supply.

## Battery Monitoring

Analog voltage and current or I2C sensors may be used. The following settings need to be set to work with a Power Zero Module (M10077):

| Parameter name    | Value |
| ----------------- | ----- |
| `BATT_MONITOR`    | 4     |
| `BATT_VOLT_PIN`   | 10    |
| `BATT_CURR_PIN`   | 18    |
| `BATT_VOLT_MULT`  | 15.3  |
| `BATT_AMP_PERVLT` | 50.0  |

The values can change between Power Zero revisions. For more information visit the [Power Zero page](https://docs.3dr.com/accessories/power-module/power-zero/).

Other Power Modules need to be adjusted accordingly.

## Onboard compass

The Control N1 has a built-in AK09940A compass. Due to potential interference, the autopilot is usually used with an external I2C compass as part of a GPS/Compass combination.

## Uploading Firmware

Any Control N1 has a preloaded ArduPilot bootloader, which allows the user to use a compatible Ground Station software to upload the `.apj` file.

Binaries are available at [https://firmware.ardupilot.org](https://firmware.ardupilot.org) in sub-folders labeled as `3DRControlN1` within each vehicle type.

For more information visit: [docs.3dr.com](https://docs.3dr.com)

## Where to Buy

[3DR Store](https://store.3dr.com/control-n1/)
