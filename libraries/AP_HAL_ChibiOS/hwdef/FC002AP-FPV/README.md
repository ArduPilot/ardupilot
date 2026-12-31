# FC002AP-FPV Flight Controller

The FC002AP-FPV (sold as the FC-002-AP-FPV) is a flight controller for FPV
aircraft produced by [Formosa Drone](https://formosa-drone.com).

![FC002AP-FPV top view](FC002AP-FPV-top.jpg "FC002AP-FPV top view")

![FC002AP-FPV bottom view](FC002AP-FPV-bottom.jpg "FC002AP-FPV bottom view")

## Features

- STM32H743 microcontroller
- ICM42688 IMU
- BMP581 and MS5611 barometers
- LIS3MDL compass
- microSD card for logging
- 8 UARTs plus USB
- 10 PWM outputs
- two I2C ports (one internal) and one CAN port
- battery voltage and current monitoring
- onboard analog OSD processor with two switchable camera inputs
- 3 GPIO pads

## UART Mapping

- SERIAL0 -> USB
- SERIAL1 -> USART1 (VTX connector, pads TX1/RX1)
- SERIAL2 -> USART2 (TX on pad TX2, RX on the SBUS pin of the HD VTX
  connector and pad RX2)
- SERIAL3 -> USART3 (GPS connector, pads TX3/RX3)
- SERIAL4 -> UART4 (HD VTX connector, pads TX4/RX4)
- SERIAL5 -> UART5 (onboard OSD processor, pads TX5/RX5)
- SERIAL6 -> USART6 (4 pin connector, pads TX6/RX6)
- SERIAL7 -> UART7 (pads TX7/RX7)
- SERIAL8 -> UART8 (pads TX8/RX8)

## RC Input

There is no dedicated RC input pin. A serial receiver can be connected to
any free UART by setting the SERIALx_PROTOCOL parameter of that port to 23.
PPM is not supported.

## PWM Output

The FC002AP-FPV supports up to 10 PWM outputs. Outputs 1 to 4 are on the ESC
connector, all outputs are also available on pads M1 to M10.

The 10 outputs are in 3 groups:

- PWM 1 and 2 in group 1 (TIM3)
- PWM 3, 4, 5 and 6 in group 2 (TIM2)
- PWM 7, 8, 9 and 10 in group 3 (TIM4)

Channels within the same group need to use the same output rate. If any
channel in a group uses DShot then all channels in the group need to use
DShot.

## GPIOs

| Pad | GPIO |
|---|---|
| GPIO1 | 60 |
| GPIO2 | 61 |
| GPIO3 | 62 |

GPIO 63 selects the camera input of the onboard video switch: low selects
camera 1, high selects camera 2.

## Battery Monitoring

The board has a builtin voltage sensor and a current sense input on the ESC
connector. Battery monitoring is not enabled by default; set BATT_MONITOR to
4 to use it. The default settings are:

- BATT_VOLT_PIN 10
- BATT_CURR_PIN 11
- BATT_VOLT_MULT 11.0
- BATT_AMP_PERVLT 59.5

## Compass

The FC002AP-FPV has a builtin LIS3MDL compass. External compasses on the I2C
pins of the GPS connector are probed automatically.

## Loading Firmware

Firmware for this board is built with the target name "FC002AP-FPV".

Once the ArduPilot bootloader is installed, firmware can be loaded and
updated with \*.apj files using any ArduPilot ground station.
