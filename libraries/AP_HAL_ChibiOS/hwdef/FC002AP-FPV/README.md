# FC002AP-FPV Flight Controller

The FC002AP-FPV (sold as the FC-002-AP-FPV) is a flight controller for FPV
aircraft produced by [Formosa Drone](https://formosa-drone.com).

More information is available on the
[FC-002-AP-FPV product page](https://formosa-drone.com/product/fc-002-ap-fpv/).

![FC002AP-FPV top view](FC002AP-FPV-top.jpg "FC002AP-FPV top view")

![FC002AP-FPV bottom view](FC002AP-FPV-bottom.jpg "FC002AP-FPV bottom view")

## Where to Buy

The FC002AP-FPV is available from
[Formosa Drone](https://formosa-drone.com/product/fc-002-ap-fpv/).

## Features

- STM32H743 microcontroller
- ICM42688 IMU
- BMP581 and MS5611 barometers
- LIS3MDL compass
- microSD card slot
- 8 UARTs plus USB
- 10 PWM outputs
- one external I2C port and one CAN port
- battery voltage and current monitoring
- one spare analog input
- onboard analog OSD processor with two switchable camera inputs
- 10V supply for the video transmitter and 5V supply for the cameras
- 3 GPIO pads

## Pinout

The connector and pad names are printed on the board, as shown in the
photos above. Pin 1 of each connector is marked with a triangle on the
board. All serial, I2C and GPIO signals use 3.3V logic.

Every signal on a connector is also available on a solder pad with the same
name. UART7 TX, UART8, PWM outputs 5 to 10 and the three GPIOs are on solder
pads only.

### ESC

| Pin | Signal              | Volt        |
|-----|---------------------|-------------|
| 1   | VBAT                | battery     |
| 2   | GND                 | GND         |
| 3   | CUR (current sense) | up to +3.3V |
| 4   | R7 (SERIAL7 RX, in) | +3.3V       |
| 5   | M1                  | +3.3V       |
| 6   | M2                  | +3.3V       |
| 7   | M3                  | +3.3V       |
| 8   | M4                  | +3.3V       |

The R7 pin is the RX pin of SERIAL7 and is intended for ESC telemetry. It is
the same signal as the RX7 pad.

### VTX

| Pin | Signal           | Volt  |
|-----|------------------|-------|
| 1   | VCC              | +10V  |
| 2   | GND              | GND   |
| 3   | Video out        |       |
| 4   | SERIAL1 TX (out) | +3.3V |
| 5   | SERIAL1 RX (in)  | +3.3V |

### HD VTX

| Pin | Signal                | Volt  |
|-----|-----------------------|-------|
| 1   | VCC                   | +10V  |
| 2   | GND                   | GND   |
| 3   | SERIAL4 TX (out)      | +3.3V |
| 4   | SERIAL4 RX (in)       | +3.3V |
| 5   | GND                   | GND   |
| 6   | SBUS (SERIAL2 RX, in) | +3.3V |

### GPS

| Pin | Signal           | Volt  |
|-----|------------------|-------|
| 1   | VCC              | +5V   |
| 2   | GND              | GND   |
| 3   | SERIAL3 RX (in)  | +3.3V |
| 4   | SERIAL3 TX (out) | +3.3V |
| 5   | I2C1 SDA         | +3.3V |
| 6   | I2C1 SCL         | +3.3V |

### UART6

The UART6 connector is the 4 pin connector next to the GPS connector.

| Pin | Signal           | Volt  |
|-----|------------------|-------|
| 1   | VCC              | +5V   |
| 2   | GND              | GND   |
| 3   | SERIAL6 RX (in)  | +3.3V |
| 4   | SERIAL6 TX (out) | +3.3V |

### CAN connector

The CAN connector is the 4 pin connector next to the microSD card slot.

| Pin | Signal | Volt |
|-----|--------|------|
| 1   | VCC    | +5V  |
| 2   | GND    | GND  |
| 3   | CAN_L  |      |
| 4   | CAN_H  |      |

### CAM1, CAM2

The two camera connectors supply 5V on pin 1 and take the analog video
signal on pin 3.

### USB switch and BEEP pad

The slide switch next to the GPS connector selects which processor is
connected to the USB connector: the flight controller, for normal use, or
the onboard OSD processor, to update its firmware.

The BEEP pad is connected to the flight controller for a buzzer. It is not
used by ArduPilot.

### ADC1 and ADC2 pads

The ADC2 pad is a spare analog input, ADC pin 7, with a maximum of 3.3V.
The ADC1 pad is not connected.

### I2C buses

The GPS connector and the SCL1 and SDA1 pads carry I2C1, which is bus 0 in
ArduPilot. The built-in compass and the MS5611 barometer are on I2C2, an
internal bus (bus 1) that is not available on a connector.

## UART Mapping

| Port    | UART   | Connector             | Protocol    | TX DMA | RX DMA |
|---------|--------|-----------------------|-------------|--------|--------|
| SERIAL0 | USB    | USB                   | MAVLink2    | ✘      | ✘      |
| SERIAL1 | USART1 | VTX                   | MAVLink2    | ✔      | ✔      |
| SERIAL2 | USART2 | HD VTX (RX only), TX2 | MAVLink2    | ✔      | ✔      |
| SERIAL3 | USART3 | GPS                   | GPS         | ✔      | ✔      |
| SERIAL4 | UART4  | HD VTX                | GPS         | ✔      | ✔      |
| SERIAL5 | UART5  | onboard OSD processor | DisplayPort | ✔      | ✔      |
| SERIAL6 | USART6 | UART6                 | None        | ✔      | ✔      |
| SERIAL7 | UART7  | ESC (RX only), TX7    | None        | ✔      | ✔      |
| SERIAL8 | UART8  | TX8 and RX8 pads      | None        | ✔      | ✔      |

SERIAL5 is connected to the onboard OSD processor, and is also on the TX5
and RX5 pads.

## RC Input

The board has no dedicated RC input pin. RC input is through a UART, which
supports all serial RC protocols. PPM is not supported.

For example, connect the receiver to the UART6 connector and set
SERIAL6_PROTOCOL to 23. SBUS and other unidirectional protocols are
connected to the RX pin. CRSF/ELRS needs both the TX and RX pins. SRXL2 is
a one-wire protocol: connect it to the TX pin only and also set
SERIAL6_OPTIONS to 4. See
[Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html)
for details.

The SBUS pin of the HD VTX connector is the RX pin of SERIAL2. To use the
SBUS output of an HD video system as RC input set SERIAL2_PROTOCOL to 23.

## OSD and Video

The board has an onboard OSD processor that overlays the OSD on the analog
video signal between the selected camera input and the video output on the
VTX connector. The processor is connected to SERIAL5 and uses MSP
DisplayPort at 115200 baud. The OSD is enabled by default with these
settings:

- SERIAL5_PROTOCOL 42
- SERIAL5_BAUD 115
- OSD_TYPE 5

GPIO 63 selects the camera: low selects CAM1 and high selects CAM2. It can
be controlled with a relay function, for example set RELAY4_FUNCTION to 1,
reboot, and then set RELAY4_PIN to 63.

An HD video system connected to the HD VTX connector can use the same OSD
type. Set SERIAL4_PROTOCOL to 42 (DisplayPort) and SERIAL5_PROTOCOL to -1.

## PWM Output

The FC002AP-FPV supports up to 10 PWM outputs. Outputs 1 to 4 are on the
ESC connector as M1 to M4, and all outputs are on the pads M1 to M10. All
outputs support DShot.

The 10 outputs are in 3 groups:

- PWM 1 and 2 in group 1 (TIM3)
- PWM 3, 4, 5 and 6 in group 2 (TIM2)
- PWM 7, 8, 9 and 10 in group 3 (TIM4)

Channels within the same group need to use the same output rate. If any
channel in a group uses DShot then all channels in the group need to use
DShot.

## Battery Monitoring

The board has a builtin voltage sensor on the battery input (VBAT pin of
the ESC connector) and a current sense input on the CUR pin of the ESC
connector, which must not exceed 3.3V.

Battery monitoring is enabled by default with these settings:

- BATT_MONITOR 4
- BATT_VOLT_PIN 10
- BATT_CURR_PIN 11
- BATT_VOLT_MULT 11.0
- BATT_AMP_PERVLT 59.5

BATT_AMP_PERVLT must be adjusted to match the current sensor of the ESC
used.

## Analog Inputs

- ADC Pin10 -> battery voltage
- ADC Pin11 -> battery current (CUR)
- ADC Pin7 -> ADC2 pad, up to 3.3V

## Compass

The FC002AP-FPV has a built-in compass. Due to potential interference, the
autopilot is usually used with an external I2C compass as part of a
GPS/Compass combination.

## CAN

The board has one CAN port. DroneCAN is not enabled by default. Set
CAN_P1_DRIVER to 1, then reboot.

## GPIOs

The PWM outputs can be used as GPIOs (relays, buttons, RPM etc). To use
them set the output's SERVOx_FUNCTION to -1. See
[GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

| Pad   | GPIO |
|-------|------|
| M1    | 50   |
| M2    | 51   |
| M3    | 52   |
| M4    | 53   |
| M5    | 54   |
| M6    | 55   |
| M7    | 56   |
| M8    | 57   |
| M9    | 58   |
| M10   | 59   |
| GPIO1 | 60   |
| GPIO2 | 61   |
| GPIO3 | 62   |

The GPIO1, GPIO2 and GPIO3 pads are outputs only.

## LED

The blue LED shows the ArduPilot status. The red LED is used by the
bootloader.

## Loading Firmware

Firmware for the FC002AP-FPV is available from the
[ArduPilot Firmware Server](https://firmware.ardupilot.org) under the
`FC002AP-FPV` target.

The board comes pre-installed with an ArduPilot compatible bootloader,
allowing the loading of \*.apj firmware files with any ArduPilot compatible
ground station.
