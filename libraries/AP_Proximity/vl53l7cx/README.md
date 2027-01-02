# ST VL53L7CX proximity backend

Disabled by default. The following example is for a Linux bench, not flight.
Set `PRX1_TYPE=19` and reboot. `PRX1_ADDR=0` selects the factory 7-bit
address 0x29 (decimal 41); a nonzero value selects an already configured
address. Use only one instance per physical sensor. The bus defaults to 0.
Identify the sensor bus with `i2cdetect -l` and replace 17 below with the
correct adapter number before building. LPn must be held high
by the module or an external pull-up to its logic supply. INT is not needed.
Stop any other driver or visualization tool using this sensor first.

```sh
./waf configure --board linux --define=AP_PROXIMITY_VL53L7CX_ENABLED=1 --define=AP_PROXIMITY_VL53L7CX_BUS=17
./waf build --targets examples/VL53L7CX
build/linux/examples/VL53L7CX
```

The example uses instance 1 and
prints the filtered boundary in meters and degrees. Initialization and
firmware upload run in an IO worker. A valid return or a genuinely empty
frame refreshes `Good`. Frames with only rejected targets do not. After
500 ms without a usable frame the status becomes `NoData`;
old faces expire via the frontend. The worker retries after sensor errors;
restart the process if Linux re-enumerates the USB adapter.

At 10 Hz the backend processes 64 native zones, using only ST status 5.
No display interpolation or filling of invalid samples is used. It assumes
an upright forward-facing module with zone 0 looking up and right,
7.5 degree angular spacing and radial ranges. This is an approximation,
not per-zone optical calibration. Verify mounting with a known target.
Use `PRX1_ORIENT=1` for an upside-down sensor and `PRX1_YAW_CORR` for yaw.
The nearest valid return per 3D face goes into the proximity boundary.

## MAVLink bench check

Stop the viewer and the console example, place a target in the center of the
field of view, then run `python3 libraries/AP_Proximity/examples/VL53L7CX/check.py`
with `pymavlink` installed. The script starts the built example with
`VL53L7CX_MAVLINK=1` and listens on localhost UDP 14677. It checks the
standard `GCS_MAVLINK::send_proximity()` output (`DISTANCE_SENSOR`, ID 132)
for horizontal sectors, not the raw 8×8 matrix. The example also sends
`NAMED_VALUE_INT PRX_FRAME` with the acquisition timestamp. The test checks
distinct frames and skips 350 cm because that is also the expired-sector value.
It needs no IMU, barometer
or running Copter. Use `--port` to change the UDP port.

## QGroundControl

With the viewer and the automated test stopped, start QGC and run:

```sh
VL53L7CX_MAVLINK=1 build/linux/examples/VL53L7CX --serial0 udp:127.0.0.1:14550
```

Open Analyze Tools → MAVLink Inspector → DISTANCE_SENSOR [10] and inspect
`current_distance` in cm. IDs 11 and 17 represent the neighboring horizontal
sectors when available. The read-only example responds to version and parameter
queries (`PRX1_TYPE`), allows changes to the distance stream interval and
rejects unsupported commands. It is not a flight controller. QGC may show
Not Ready; do not use this bench link for flight or mission management.

## Vendor files

STMicroelectronics X-CUBE-TOF1, revision `c12709c3ac802d91dd2a215178f53cb94c024709`,
[VL53L7CX component](https://github.com/STMicroelectronics/x-cube-tof1/tree/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l7cx).
`vl53l7cx_api.h`, `vl53l7cx_buffers.h` and `vl53l7cx_api.inc` (upstream
`modules/vl53l7cx_api.c`) are ST's ULD and sensor firmware. The local ULD
copies frame headers into aligned storage and checks frame and enabled 8×8
block sizes before copying results. See `LICENSE.md`
for the ST license and binary redistribution conditions. The wrapper compiles
this C code only when enabled. `platform.h` and the AP_HAL implementation
are local, not ST's STM32 platform layer.
