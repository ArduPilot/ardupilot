# Plane Follow

This script implements follow functionality for Plane. The plane must be
flying in fixed wing mode and will trigger on a scripting switch or AUX function.

The target plane must be connected via MAVLink and sending mavlink updates to the chase/follow plane running this script.
The updates must include the target's heading, as the GLOBAL_POSITION_INT messages of ArduPilot vehicles do. The yaw in
ATTITUDE is not used. A target that sends no heading is not followed properly: the plane is steered as if the target were
heading north, or still on the last heading received. With FOLL_OFS_TYPE 1 the updates of such a target are ignored.

The MAV_SYSID of the target must be set in FOLL_SYSID on the follow plane,
and **must be different** from the MAV_SYSID of the following plane.

| Parameter | Target Plane | Follow Plane |
| --------- | ------------ | ------------ |
| MAV_SYSID | 1 | 2 |
| FOLL_ENABLE | n/a | 1 |
| FOLL_SYSID | n/a | 1 |

The script reads FOLL_SYSID only when it starts. Restart scripting or reboot the follow plane after
changing it, otherwise the script does not use the roll of the new target.

## Parameters

The script adds the following parameters to control its behaviour. It uses
the existing FOLL parameters that are used for the Copter FOLLOW mode. In addition
the following "FOLLP" parameters are added.

### FOLLP_FAIL_MODE

This is the mode the plane will change to if following fails. Failure happens
if the following plane loses telemetry from the target, or the distance exceeds
FOLL_DIST_MAX, for longer than FOLLP_TIMEOUT. Following is then switched off, and
does not resume if the target comes back: switch following off and on again.

If the plane refuses this mode, or the value is GUIDED or not a flight mode, it changes
to RTL instead. A mode that is refused or does not exist is reported with the message
"PFollow: FOLLP_FAIL_MODE (value) failed, trying RTL".

If there has been no target since following was switched on, there is none to lose:
the plane stays in GUIDED until the script finds the target.

### FOLLP_EXIT_MODE

The flight mode the plane will switch to when following is switched off. It is only
used while follow still has the GUIDED mode it was switched on in: if the pilot, the
ground station, a failsafe or a fence has changed the mode since, that mode is kept.

If the plane cannot change to this mode, because the value is not a flight mode or the
plane refuses it, following is still switched off but the plane stays in GUIDED. The
script then sends the message "PFollow: FOLLP_EXIT_MODE (value) failed, still GUIDED":
select another mode.

### FOLLP_ACT_FN

The scripting action that will trigger the plane to start following. When this
happens the plane will switch to GUIDED mode and the script will use guided mode
commands to steer the plane towards the target.

Following stops when the plane leaves that GUIDED mode, whether the pilot, the ground
station, a failsafe or a fence changed the mode. The script sends the message "PFollow:
paused, switch off and on to resume", and does not steer the plane again if it returns
to GUIDED: switch following off and on again to resume.

A fence breach with FENCE_ACTION 6 or 7 (GUIDED) does not stop following, because the
plane is in GUIDED already. Use FENCE_ACTION 1 (RTL) if the fence has to stop it. With
FENCE_ACTION 7 the throttle follows the pilot's stick from the breach until the plane leaves
GUIDED: with the stick at idle the plane descends to the ground, although it is still following.

Following cannot be switched on while the plane is in GUIDED because of a fence breach
(FENCE_ACTION 6 or 7). Once the plane is back inside the fence, select another mode and
then switch following on. Always select the other mode first: if the plane was already in
GUIDED before the breach, following is refused only until the breach clears. It can then be
switched on while the plane is still flying to the fence's return point and, with
FENCE_ACTION 7, while the throttle still follows the pilot's stick.

### FOLLP_TIMEOUT

If the target is lost, this is the timeout to wait to re-acquire the target before
triggering FOLLP_FAIL_MODE. A target that stops transmitting only counts as lost after
FOLL_TIMEOUT (3 seconds by default), so with the defaults the plane changes to
FOLLP_FAIL_MODE about 13 seconds after the target's last position message.

With FOLLP_TIMEOUT 0 there is no wait: once the target has been found, a single script update
without it ends following, even if the target is still transmitting. The target turning at
30 degrees of bank can cause this, and so can a jump in its position.

During the wait the plane keeps the airspeed and altitude it was last sent and, after
2 seconds, flies the target's last heading. If a turning target goes beyond FOLL_DIST_MAX,
that heading can be about 2 seconds old with the default FOLL_ACCEL_H and FOLL_JERK_H, and
older with a lower FOLL_JERK_H. The plane does not slow down, so with a long timeout it can
overtake a target that has gone silent ahead of it.

### FOLLP_OVRSHT_DEG

This is for the heuristic that uses the difference between the follow vehicle's heading and
the direction to its offset position to determine if the vehicle has overshot. The angle is only
used for steering, not for the speed. 75 degrees is a good start but tune for your circumstances.

### FOLLP_TURN_DEG

This is for the heuristic that uses how much the target's heading has changed in the last
2 seconds to determine if the target vehicle is executing a turn.
15 degrees is a good start but tune for your circumstances.

### FOLLP_DIST_CLOSE

One of the most important heuristics the follow logic uses to match the heading and speed
of the target plane is to trigger different behavior when the target location is "close".
How close is determined by this value, likely a larger number makes more sense for larger
and faster vehicles and lower values for smaller and slower vehicles. Tune for your circumstances.

A target more than 4 times this distance away is too far for its heading and roll to matter,
so the follow vehicle steers at the offset position and ignores them.

### FOLLP_ALT_OVR

The follow logic can have the follow vehicle track the altitude of the target, but setting a value
in FOLLP_ALT_OVR allows the follow vehicle to follow at a fixed altitude regardless of the altitude
of the target. The FOLLP_ALT_OVR is in meters in FOLL_ALT_TYPE frame.

### FOLLP_D_P

The follow logic uses two PID controllers for controlling speed, the first uses distance (D)
as the error. This is the P gain for the "D" PID controller.

### FOLLP_D_I

The follow logic uses two PID controllers for controlling speed, the first uses distance (D)
as the error. This is the I gain for the "D" PID controller.

### FOLLP_D_D

The follow logic uses two PID controllers for controlling speed, the first uses distance (D)
as the error. This is the D gain for the "D" PID controller.

### FOLLP_V_P

The follow logic uses two PID controllers for controlling speed, the second uses velocity (V)
as the error. This is the P gain for the "V" PID controller.

### FOLLP_V_I

The follow logic uses two PID controllers for controlling speed, the second uses velocity (V)
as the error. This is the I gain for the "V" PID controller.

### FOLLP_V_D

The follow logic uses two PID controllers for controlling speed, the second uses velocity (V)
as the error. This is the D gain for the "V" PID controller.

### FOLLP_LKAHD

Time to "lookahead" when calculating distance errors.

## Operation

Enable Lua scripting by setting `SCR_ENABLE = 1` on the FOLLOW plane.

Install the plane_follow.lua script in the `APM/scripts` directory on the flight
controller's microSD card on the FOLLOW plane.

Install the pid.lua, mavlink_attitude.lua files
in the `APM/scripts/modules` directory on the SD card on the FOLLOW plane.

Install the mavlink_msgs.lua files
in the `APM/scripts/modules/mavlink` directory on the SD card on the FOLLOW plane.

No scripts are required on the target plane.

Review the above parameter descriptions and decide on the right parameter values for your vehicle and operations.

Most of the follow logic is in AP_Follow library, which is part of the ArduPilot c++
code, so this script just calls the existing methods to do things like
lookup the SYSID of the vehicle to follow and calculate the direction and distance
to the target, which should ideally be another fixed wing plane, or VTOL in
fixed wing mode.

The target location the plane will attempt to achieve will be offset from the target
vehicle location by FOLL_OFS_X and FOLL_OFS_Y. FOLL_OFS_Z will be offset against the
target vehicle, but also FOLL_ALT_TYPE will determine the altitude frame that the vehicle
will use when calculating the target altitude. See the definitions of these
parameters to understand how they work. FOLLP_ALT_OVR will override the operation of FOLL_OFS_Z
setting a fixed altitude for the following plane in FOLL_ALT_TYPE frame.

The existing FOLL_YAW_BEHAVE and FOLL_POS_P parameters are ignored by Plane Follow.

To ensure the follow plane gets timely updates from the target, the MAVx_POSITION and MAVx_EXTRA1
telemetry stream rate parameters on the target plane should be increased to increase the rate that the GLOBAL_POSITION_INT
and ATTITUDE mavlink messages are sent. The default on Plane is 1Hz, a good value is probably 8Hz or 10Hz but
some testing should be done to confirm the best rate for your telemetry radios and vehicles. Reboot the
target plane after changing these parameters.

To prevent Mission Planner, QGC, MAVproxy or any other ground control station connected to the target plane
from requesting a different stream rate, also set MAVx_OPTIONS bit 2 for the matching mavlink port, and keep
the bits that are already set. The port then ignores REQUEST_DATA_STREAM, but a ground control station can
still change the rate of a single message with MAV_CMD_SET_MESSAGE_INTERVAL.

The number in `MAVx_` counts only the ports that use MAVLink. `MAV1_` is SERIAL0 (USB on most boards),
so for a telemetry radio on Telem1 = SERIAL1 set on the target plane

- MAV2_OPTIONS = 4, plus the value of any other bits already set
- MAV2_POSITION = 10
- MAV2_EXTRA1 = 10

Ideally the connection is direct plane-to-plane and not routed via a Ground Control Station. This has been tested with 2x HolyBro SiK telemetry radios, one in each plane. RFD900 radios might work and LTE or other IP radio based connections will probably work well, but haven't been tested. Some users have reported using ESP32 WiFi modules configured with one of the radios set to be in station mode. Fast telemetry updates from the target to the following plane will give the best results.
