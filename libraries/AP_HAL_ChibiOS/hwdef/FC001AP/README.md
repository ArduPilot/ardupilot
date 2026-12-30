# FC001AP Flight Controller

The FC001AP (sold as the FC-001-AP) is a flight controller produced by
[Formosa Drone](https://formosa-drone.com). Its design is based on the
CubeOrange+ and it shares the CubeOrange pin assignments, with a different
set of IMUs.

More information is available on the
[FC-001-AP product page](https://formosa-drone.com/product/fc-001-ap/).

![FC001AP top view](FC001AP-top.jpg "FC001AP top view")

## Where to Buy

The FC001AP is available from
[Formosa Drone](https://formosa-drone.com/product/fc-001-ap/).

## Features

- STM32H757 microcontroller
- Three IMUs: two ICM42688 and one BMI088
- internal heater for IMU temperature control
- two MS5611 SPI barometers
- AK09918 magnetometer on the internal I2C bus
- STM32F103 IOMCU for RC input and the main PWM outputs
- FRAM parameter storage
- microSD card slot
- 5 UARTs plus USB
- 14 PWM outputs
- two I2C and two CAN ports
- two power brick inputs with voltage and current monitoring

## Pinout

![FC001AP connector layout](FC001AP-ports.png "FC001AP connector layout")

The POWER 1 and POWER 2 connectors, the CONS / SBUSo header and the RC IN,
MAIN OUT and AUX OUT servo header are at the rear of the board:

![FC001AP power and output connectors](FC001AP-outputs.jpg "FC001AP power and output connectors")

## Connectors

The GPS, TELEM, CAN, I2C, ADC and USB connectors are JST-GH. Pin 1 is the 5V
supply. The last pin is ground, except on the USB connector, which has
ground on pin 4. Serial and I2C signals use 3.3V logic.

### TELEM 1, TELEM 2

| Pin | Signal   | Volt  |
|-----|----------|-------|
| 1   | VCC      | +5V   |
| 2   | TX (out) | +3.3V |
| 3   | RX (in)  | +3.3V |
| 4   | CTS      | +3.3V |
| 5   | RTS      | +3.3V |
| 6   | GND      | GND   |

### GPS 1

| Pin | Signal            | Volt  |
|-----|-------------------|-------|
| 1   | VCC               | +5V   |
| 2   | TX (out)          | +3.3V |
| 3   | RX (in)           | +3.3V |
| 4   | I2C1 SCL          | +3.3V |
| 5   | I2C1 SDA          | +3.3V |
| 6   | Safety switch     | +3.3V |
| 7   | Safety switch LED | +3.3V |
| 8   | GND               | GND   |

### GPS 2

| Pin | Signal   | Volt  |
|-----|----------|-------|
| 1   | VCC      | +5V   |
| 2   | TX (out) | +3.3V |
| 3   | RX (in)  | +3.3V |
| 4   | I2C2 SCL | +3.3V |
| 5   | I2C2 SDA | +3.3V |
| 6   | GND      | GND   |

### I2C 2

| Pin | Signal   | Volt  |
|-----|----------|-------|
| 1   | VCC      | +5V   |
| 2   | I2C2 SCL | +3.3V |
| 3   | I2C2 SDA | +3.3V |
| 4   | GND      | GND   |

### CAN 1, CAN 2

| Pin | Signal | Volt |
|-----|--------|------|
| 1   | VCC    | +5V  |
| 2   | CAN_H  | +12V |
| 3   | CAN_L  | +12V |
| 4   | GND    | GND  |

### ADC

| Pin | Signal | Volt         |
|-----|--------|--------------|
| 1   | VCC    | +5V          |
| 2   | ADC IN | up to +3.3V  |
| 3   | GND    | GND          |
| 4   | GND    | GND          |

### USB

| Pin | Signal     | Volt  |
|-----|------------|-------|
| 1   | VBUS       | +5V   |
| 2   | D+         | +3.3V |
| 3   | D-         | +3.3V |
| 4   | GND        | GND   |
| 5   | Buzzer     |       |
| 6   | Status LED |       |

### SPKT

The SPKT connector is a 3 pin 2.54mm header next to the CAN 2 connector.
Pin 1 (3.3V) is the pin nearest the centre of the board and pin 3 (DSM) is
the pin nearest the edge.

| Pin | Signal | Volt  |
|-----|--------|-------|
| 1   | VCC    | +3.3V |
| 2   | GND    | GND   |
| 3   | DSM    | +3.3V |

### CONS / SBUSo

The CONS / SBUSo connector is a 2x3 pin 2.54mm header beside the POWER 1
connector. Looking at the rear of the board with the servo header at the
bottom, the two ground pins (5 and 6) are the bottom row, nearest the servo
header, and pin 1 (SBUS out) is in the top row, on the side away from the
POWER 1 connector. Pins 1, 3 and 5 are the column away from POWER 1 and
pins 2, 4 and 6 are the column next to it.

Pin 3 carries the servo rail voltage, which can be higher than 3.3V. Do not
connect it to the SERIAL5 pins.

| Pin | Signal             | Volt       |
|-----|--------------------|------------|
| 1   | SBUS out           | +3.3V      |
| 2   | SERIAL5 TX (out)   | +3.3V      |
| 3   | Servo rail voltage | servo rail |
| 4   | SERIAL5 RX (in)    | +3.3V      |
| 5   | GND                | GND        |
| 6   | GND                | GND        |

### POWER 1, POWER 2

The POWER connectors are 6 pin with a 2.0mm pitch. Looking at the rear of
the board with the servo header at the bottom, pins 1 and 2 (5V) are the two
right-hand pins of each connector, on the AUX OUT side.

| Pin | Signal  | Volt        |
|-----|---------|-------------|
| 1   | VCC     | +5V         |
| 2   | VCC     | +5V         |
| 3   | CURRENT | up to +3.3V |
| 4   | VOLTAGE | up to +3.3V |
| 5   | GND     | GND         |
| 6   | GND     | GND         |

### RC IN, MAIN OUT and AUX OUT

The servo header has three rows. With the board the right way up, the top
row is ground, the middle row is the servo rail voltage and the bottom row
is signal. The RC IN column supplies 5V to the receiver on its middle pin.

### Safety switch and buzzer

The safety switch and its LED are on pins 6 and 7 of the GPS 1 connector.
The buzzer is on pin 5 of the USB connector.

### I2C buses

GPS 1 carries I2C1. GPS 2 and I2C 2 both carry I2C2. In ArduPilot, I2C2 is
bus 0 and I2C1 is bus 1. The built-in compass is on a separate internal bus.

## UART Mapping

| Port    | UART   | Connector         | Protocol | TX DMA | RX DMA |
|---------|--------|-------------------|----------|--------|--------|
| SERIAL0 | USB    | USB               | MAVLink2 | ✘      | ✘      |
| SERIAL1 | USART2 | TELEM 1 (RTS/CTS) | MAVLink2 | ✔      | ✔      |
| SERIAL2 | USART3 | TELEM 2 (RTS/CTS) | MAVLink2 | ✔      | ✔      |
| SERIAL3 | UART4  | GPS 1             | GPS      | ✔      | ✘      |
| SERIAL4 | UART8  | GPS 2             | GPS      | ✘      | ✔      |
| SERIAL5 | UART7  | CONS / SBUSo      | None     | ✔      | ✔      |
| SERIAL6 | USB    | USB (2nd port)    | SLCAN    | ✘      | ✘      |

## RC Input

RC input is on the RC IN pin and is handled by the IOMCU, which supports all
unidirectional RC protocols. Spektrum satellite receivers can be connected
to the SPKT connector.

Bi-directional protocols such as CRSF/ELRS and SRXL2 need a full UART. For
example, connect the receiver to TELEM 2 and set SERIAL2_PROTOCOL to 23. See
[Radio Control Systems](https://ardupilot.org/copter/docs/common-rc-systems.html)
for details.

SBUS output on the SBUS out pin of the CONS / SBUSo header is enabled with
BRD_SBUS_OUT.

## PWM Output

The FC001AP supports up to 14 PWM outputs. Outputs 1 to 8 are the MAIN OUT
pins, driven by the IOMCU. Outputs 9 to 14 are the AUX OUT pins 1 to 6,
driven directly by the STM32H757, and support DShot and bi-directional
DShot.

The MAIN outputs use 3.3V signal levels by default. They can be switched to
5V by setting
[BRD_PWM_VOLT_SEL](https://ardupilot.org/copter/docs/parameters.html#brd-pwm-volt-sel-set-pwm-out-voltage)
to 1. The AUX outputs always use 3.3V signal levels.

The 8 MAIN outputs are in 3 groups:

- MAIN OUT 1 and 2 in group 1
- MAIN OUT 3 and 4 in group 2
- MAIN OUT 5, 6, 7 and 8 in group 3

The MAIN outputs support DShot when
[BRD_IO_DSHOT](https://ardupilot.org/copter/docs/parameters.html#brd-io-dshot-load-dshot-fw-on-io)
is set to 1, which loads the DShot firmware on the IOMCU. They are driven
through a one-way buffer, so they do not support bi-directional DShot.
Setting BRD_IO_DSHOT to 1 disables PPM, DSM, iBus, SUMD, SRXL and ST24 input
on the RC IN pin. SBUS on that pin, and DSM receivers on the SPKT connector,
continue to work. FPort on the RC IN pin also works, but only while
BRD_SBUS_OUT is 0, because FPort and SBUS output share a UART.

The 6 AUX outputs are in 2 groups:

- AUX OUT 1, 2, 3 and 4 (PWM 9 to 12) in group 1 (TIM1)
- AUX OUT 5 and 6 (PWM 13 and 14) in group 2 (TIM4)

Channels within the same group need to use the same output rate. If any
channel in a group uses DShot then all channels in the group need to use
DShot.

## Battery Monitoring

The board has two power module inputs, POWER 1 and POWER 2, each with
analog voltage and current sensing. The power module supplies 5V to the
board, and its voltage and current sense signals must not exceed 3.3V.

Battery monitoring on POWER 1 is enabled by default:

- BATT_MONITOR 4
- BATT_VOLT_PIN 14
- BATT_CURR_PIN 15
- BATT_VOLT_MULT 12.02
- BATT_AMP_PERVLT 39.877

To monitor POWER 2 set BATT2_MONITOR to 4 and reboot. The defaults are then:

- BATT2_VOLT_PIN 13
- BATT2_CURR_PIN 4
- BATT2_VOLT_MULT 12.02
- BATT2_AMP_PERVLT 39.877

These defaults are for the PW-XT60 power module supplied with the board
(3S to 8S input, 30A continuous). BATT_VOLT_MULT and BATT_AMP_PERVLT (and the
BATT2 equivalents) must be adjusted if a different power module is used.

## Analog Inputs

- ADC Pin14 -> POWER 1 voltage
- ADC Pin15 -> POWER 1 current
- ADC Pin13 -> POWER 2 voltage
- ADC Pin4 -> POWER 2 current
- ADC Pin18 -> 5V supply sense
- ADC Pin8 -> ADC connector input, up to 3.3V

## Compass

The FC001AP has a built-in compass. Due to potential interference, the
autopilot is usually used with an external I2C compass as part of a
GPS/Compass combination.

## CAN

The board has two CAN ports. DroneCAN is not enabled by default. Set
CAN_P1_DRIVER to 1 for CAN 1 and CAN_P2_DRIVER to 1 for CAN 2, then reboot.

## GPIOs

The PWM outputs can be used as GPIOs. To use them set the output's
SERVOx_FUNCTION to -1. The AUX outputs (GPIO 50 to 55) can be used as inputs
or outputs (relays, buttons, RPM etc). The MAIN outputs (GPIO 101 to 108)
are output only, so they can be used for relays but not for buttons or RPM
sensors. See
[GPIOs](https://ardupilot.org/copter/docs/common-gpios.html) for details.

| Output     | GPIO |
|------------|------|
| AUX OUT 1  | 50   |
| AUX OUT 2  | 51   |
| AUX OUT 3  | 52   |
| AUX OUT 4  | 53   |
| AUX OUT 5  | 54   |
| AUX OUT 6  | 55   |
| MAIN OUT 1 | 101  |
| MAIN OUT 2 | 102  |
| MAIN OUT 3 | 103  |
| MAIN OUT 4 | 104  |
| MAIN OUT 5 | 105  |
| MAIN OUT 6 | 106  |
| MAIN OUT 7 | 107  |
| MAIN OUT 8 | 108  |

## Loading Firmware

Firmware for the FC001AP is available from the
[ArduPilot Firmware Server](https://firmware.ardupilot.org) under the
`FC001AP` target.

The board comes pre-installed with an ArduPilot compatible bootloader,
allowing the loading of \*.apj firmware files with any ArduPilot compatible
ground station.
