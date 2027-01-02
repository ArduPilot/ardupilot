# FC001AP-FPV Flight Controller

The FC001AP-FPV (sold as the FC-001-AP-FPV) is a compact flight controller
produced by [Formosa Drone](https://formosa-drone.com).

![FC001AP-FPV top view](FC001AP-FPV-top.jpg "FC001AP-FPV top view")

![FC001AP-FPV bottom view](FC001AP-FPV-bottom.jpg "FC001AP-FPV bottom view")

## Features

- STM32H743 microcontroller
- ICM42688 IMU
- MS5611 barometer
- microSD card for logging
- 6 UARTs plus USB
- 8 PWM outputs
- two I2C and two CAN ports
- battery voltage and current monitoring
- buzzer output

## UART Mapping

- SERIAL0 -> USB
- SERIAL1 -> USART1 (RC input)
- SERIAL2 -> USART2 (TELEM 1), with RTS/CTS flow control
- SERIAL3 -> USART3 (TELEM 2), with RTS/CTS flow control
- SERIAL4 -> USART6
- SERIAL5 -> UART7 (GPS 1)
- SERIAL6 -> UART8 (GPS 2)

## RC Input

RC input is on USART1 (SERIAL1), which is configured for RC input by default
and supports all serial RC protocols. PPM is not supported.

- SBUS and other inverted protocols are connected to the USART1 RX pin
- FPort requires connection to the USART1 TX pin, see
  [FPort receivers](https://ardupilot.org/copter/docs/common-FPort-receivers.html)
- CRSF and ELRS require both the USART1 TX and RX pins

## PWM Output

The FC001AP-FPV supports up to 8 PWM outputs. All outputs support DShot.

The 8 outputs are in 3 groups:

- PWM 1, 2, 3 and 4 in group 1 (TIM2)
- PWM 5 and 6 in group 2 (TIM3)
- PWM 7 and 8 in group 3 (TIM4)

Channels within the same group need to use the same output rate. If any
channel in a group uses DShot then all channels in the group need to use
DShot.

## Battery Monitoring

The board has voltage and current sense inputs for an external power module.
Battery monitoring is not enabled by default; set BATT_MONITOR to 4 to use
it. The default settings are:

- BATT_VOLT_PIN 10
- BATT_CURR_PIN 11
- BATT_VOLT_MULT 11.0
- BATT_AMP_PERVLT 59.5

## Compass

The FC001AP-FPV does not have a builtin compass. External compasses on the
I2C ports are probed automatically.

## Loading Firmware

Firmware for this board is built with the target name "FC001AP-FPV".

Once the ArduPilot bootloader is installed, firmware can be loaded and
updated with \*.apj files using any ArduPilot ground station.
