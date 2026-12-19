# Tilt Servo Failure Detection

[ServoFailDetect.lua](ServoFailDetect.lua) monitors two QuadPlane tilt servos.
It compares each reported angle with the current PWM demand and a slew-limited
model, and reports stuck or disconnected servos. **Motor shutdown is enabled
by default** (`REPORT_ONLY = false`). The applet can stop the motor on a
failed side when the opposite servo is healthy and the flight mode permits it.

The supplied script works without edits on Plane 4.7.3 with the Phoenix
mapping and standard DroneCAN actuator Status feedback. Left tilt on SERVO15
is paired with motor output SERVO11, and right tilt on SERVO16 with SERVO13.
For vendor testing, set `REPORT_ONLY = true` to keep detection, logging
and mapping checks active without writing either motor output.

## Installation and setup

On an existing Phoenix, verify that the [servo configuration table](#servo-configuration-table)
matches the aircraft's output pairs and calibration. If it does, replace the
old script with the supplied file so only one copy runs. Reboot the flight
controller on the ground and check both output pairs in Messages. The new
`SFD` log format adds `Dt`, and restarting Lua alone retains the old format.

The applet stores its configuration in the Lua file and creates no parameters.
Replacing the file restores the Phoenix defaults, including motor shutdown.
To disable the applet, remove it from `APM/scripts` and reload on the ground.

### Vendor setup and test flights

1. Use a QuadPlane build with scripting, logging, auxiliary arming checks and
   CAN servo position telemetry through `servo_telem`. Enable scripting with
   `SCR_ENABLE = 1` and reboot.
2. For initial setup and test flights, set `REPORT_ONLY = true` near the top
   of `ServoFailDetect.lua`. Configure both servo and motor outputs in
   `servo_config` for the aircraft. Keep both tilt servos' `SERVOx_MIN` and
   `SERVOx_MAX` within 1000–2000 µs for motor shutdown, including when
   using `SendServoAsPWM`. Check the [calibration instructions](#servo-configuration-table)
   and [telemetry requirements](#telemetry-limitation) for your setup.
3. Copy the configured script to the autopilot's `APM/scripts` directory,
   then restart scripting or reboot on the ground. Repeat after any edits.
4. With propellers removed, check the reported channel mapping, move both
   servos through their range and verify the logged positions at both
   endpoints and at intermediate commands. Include the fastest expected
   tilt changes. With a wider PWM span, the model can lag a healthy
   servo long enough to trigger a false shutdown. Also check the slowest
   transitions with a simulated mid-travel jam. A slow sweep can look
   like recovery if the command stays near the jam for over two seconds.
   Test each failure separately and both together before using motor shutdown.
5. Fly several normal flights, including transitions, with `REPORT_ONLY = true`.
   Review warnings, `SCHK`, `CSRV`, `SFD` and servo PWM logs
   after each flight. Check for false detections and long callback gaps.
   Correct any problems and repeat the report-only flights.
6. Once several flights show no false detections, set `REPORT_ONLY = false`
   without changing either motor assignment. Reload the script as in step 3.
   With propellers removed, simulate a servo failure and verify that the ESC
   stops the motor physically attached to that servo and that the opposite
   motor keeps running.
   Repeat for the other side before flying with shutdown enabled.

### Firmware and pre-arm checks

The applet uses zero-based telemetry slots. For example, outputs 15 and 16
must report in slots 14 and 15. The Himark backend in Plane 4.7.3
subtracts one from an already zero-based servo ID. Himark servos require
firmware with the [Himark indexing fix](https://github.com/ArduPilot/ardupilot/commit/e204ca77a8012342b52af17beb78adaca598113c).

The applet uses the live value of `Q_M_PWM_MIN` directly for shutdown, with
no fallback to `SERVOx_MIN`. Normal QuadPlane motor checks reject a minimum
of zero. Verify that the configured value means stop for the selected
protocol and ESC. For example, reversible DShot treats 1000 µs as full
reverse and 1500 µs as stop.

**Reversed motor outputs are unsupported.** With `Q_M_PWM_TYPE` 8 or 9,
normal motor commands honour `SERVOx_REVERSED`, but the applet writes raw
PWM. On a reversed output, the shutdown value can command full throttle.

Only this applet should apply timed SRV output overrides to the two motor
channels. Each channel has a single timeout, so releasing a shutdown can
cancel an override from another script or controller.

While disarmed, the applet checks both telemetry slots, including with the
safety switch engaged or `REPORT_ONLY = true`. Each slot must supply a
finite position at most one second old. A missing or stale position blocks
arming and the message names the output and slot. This check tests freshness.
It cannot establish that the servo moves correctly or that the slot belongs
to the intended actuator. Verify both on the bench.

### Restarting scripting in flight

If scripting starts while armed, the applet reports servo faults but leaves
motor control to the flight controller even with `REPORT_ONLY = false`.
Shutdown becomes available on a subsequent arming after this instance has
passed its checks while disarmed. A configuration that always reports armed
keeps the applet in report-only mode from startup. With `REPORT_ONLY = true`,
shutdown stays disabled across disarming and rearming.

Restarting Lua discards its fault history. If the applet is already holding
a motor stopped, the new instance cannot renew the previous override.
When it expires the flight controller can drive that motor again. Defer a
restart until after landing if the aircraft depends on that shutdown.

For scripting restarts, custom 4.6 builds with servo telemetry need the
firmware change that
[resets auxiliary arming authorizations on script startup](https://github.com/ArduPilot/ardupilot/commit/f72022f606915837b0673e92abd4b4be5334cbc1).

## Servo configuration table

The table must contain exactly two rows, left first, then right. Both motor
outputs are required in both modes. The supplied Phoenix settings are shown below.

```lua
local servo_config = {
    -- Servo   Name          Motor   Angle at MIN   Angle at MAX
    {  15,     "Left Tilt",    11,        -57.5,          57.5 },
    {  16,     "Right Tilt",   13,        -57.5,          57.5 },
}
```

| Column | Meaning |
| -------- | --------- |
| Servo | 1-based SERVO output channel (1–32). |
| Name | Servo name used in status messages. |
| Motor | 1-based SERVO output channel (1–32) of the motor on the same side. |
| Angle at MIN | Reported servo angle in degrees at this servo's `SERVOx_MIN`. |
| Angle at MAX | Reported servo angle in degrees at this servo's `SERVOx_MAX`. |

The applet assumes a linear relationship between PWM and angle across the
configured range. DroneCAN unitless and Himark commands clamp at 1000 and
2000 µs. Wider endpoints can make a healthy servo appear stuck even when
both endpoint angles are correct.

Standard DroneCAN can send a wider range with `SendServoAsPWM` enabled
(bit 4 of `CAN_Dx_UC_OPTION`). This setting applies to all servos on that
driver. Verify that each supports PWM commands and its configured range.
Himark commands retain the 1000–2000 µs limit regardless of this setting.

Even when the servo accepts wider commands, a mid-travel sample outside
both tolerances can start the stuck timer. On a full step from 800 to
2200 µs, the 500 µs/s model takes about 2.4 seconds to come within
tolerance of the final position. This can exceed the two-second fault
timer. Use wider endpoints only for report-only evaluation.

Calibrate each servo separately using its reported angles in degrees.
`SERVOx_REVERSED` is already reflected in the commanded PWM and does not
swap the calibration values. The two angles must differ and may decrease
as PWM increases. The applet reads both PWM endpoints once at startup.
After changing `SERVOx_MIN` or `SERVOx_MAX`, remeasure the angles at both
endpoints, update the table and restart scripting on the ground.

Each row pairs a tilt servo output with the motor output on the same side.
`Q_TILT_MASK` must select exactly two logical motors from Motor1 through
Motor12, even in report-only mode. Each motor output must use a different
motor function selected by that mask. All four output channels must be
distinct. The applet checks these function assignments
and the tilt mask against their startup values before arming and driving an
output. A change while armed lets any existing override expire and suspends
shutdown until the disarmed checks pass. After deliberately remapping outputs,
restart scripting on the ground and verify the physical pairing again.

The tilt output function must match its row. Use TiltMotorsFront (41) or
TiltMotorsRear (45) for a shared tilt command, TiltMotorFrontLeft/Right (75/76) or TiltMotorRearLeft/Right (46/47)
for side-specific commands. On the Phoenix, `Q_TILT_MASK = 20` selects
Motor3 (`SERVO11_FUNCTION = 35`) and Motor5 (`SERVO13_FUNCTION = 37`).
The mask cannot detect swapped left and right motor assignments. Verify
the physical pairs with the propellers removed.

## Telemetry limitation

On firmware with `last_position_ms()`, only updates carrying a measured
position advance the timestamp used by the applet. DroneCAN circuit-status
frames can continue after position feedback stops. Their voltage and current
readings cannot keep a cached angle fresh.

On Plane 4.7.3 and custom 4.6 builds with `get_telem()` but no
`last_position_ms()`, the applet automatically uses `last_update_ms()`.
Standard DroneCAN actuator Status includes position with every update.
During commissioning, verify that it is the only source updating each
slot. The shared timestamp cannot distinguish a position update from a
Lua script writing only force, speed or duty cycle to the same slot.

With a shared timestamp, a slot that has reported a field outside actuator
Status (such as voltage or temperature) is ineligible until the flight
controller reboots. The applet reports `SERVOx: need position timestamp`,
blocks arming and inhibits both motor overrides. Devices such as Himark
that report voltage together with position also require firmware with the
position timestamp.

Use a backend that publishes a measured position only when a new position
arrives from the servo. Serial Volz can republish cached positions for five
seconds after the last response. PiccoloCAN can republish a cached position
when a status-B packet arrives. Both are unsuitable even with a position
timestamp.

## Detection and motor shutdown

The model slews towards the current output at up to 500 µs of PWM per
second of elapsed time. A 20 ms callback interval allows the flown script's
10 µs step. An 80 ms interval allows 40 µs.

For an active servo, the stuck timer starts when a fresh position differs
from **both** the model and the angle commanded by the current PWM by more
than 14% of the calibrated range. This lets a fast servo track the command
ahead of the model. Agreement with the model clears a pending position
error. If fresh samples cross from one side of the model's tolerance
band to the other, the timer restarts.

During a brief reversal a healthy servo can follow each command without
reaching either endpoint or crossing the model. The applet measures
travel from the first error or the latest reported turning point. At
each turn it saves a new start time only if demand moved more than 14%
of the range from the last saved demand. It checks every callback, so
a ramp that returns to the saved demand between samples still counts.
Once the servo travels more than 14% of its range and is moving towards
demand, the timer counts from that saved time. Continued travel in one
direction or oscillation short of a fixed demand cannot keep extending
the timer.

After that much travel, reaching demand while moving ahead of the model
cancels the timer.

A gap in position samples can hide a reversal, even when the readings
on either side are identical. The applet checks for this when demand has
moved more than 14% from the saved demand and the gap exceeds the time
the model needs to travel 14% of the range (280 ms for 1000–2000 µs
endpoints). If the first returning position agrees with demand, the
applet records any turn it sees and defers confirmation until the next
fresh position. A second consecutive match cancels the timer. A single
match leaves the timer running.

A subsequent error outside both tolerances starts a new timer. The pending
error still blocks shutdown of the opposite motor until the model agrees.
If demand stays near a stationary jam for both samples after a gap,
detection can take another two seconds once demand moves away. With
sparse feedback, repeated returns to the jammed angle can postpone
detection indefinitely. Check actual feedback intervals during test
flights. At 4 Hz the nominal interval is 250 ms, only 30 ms below the
gap threshold for 1000–2000 µs endpoints. Feedback jitter can also
look like movement and delay confirmation.

Confirmation requires a fresh sample still outside model tolerance more
than two seconds after the last start or restart. If a servo jams ahead
of the model, the model can pass through the jammed angle and clear the
pending error. Detection then takes another two seconds after the model
leaves tolerance.

Sparse feedback can miss the moment a healthy servo reaches demand.
A reversal shorter than 14% of travel can also leave the timer running
even after the servo returns to demand. Rapid repeated reversals can
therefore cause a false shutdown. Check the fastest expected reversals
at the actual feedback rate in report-only mode.

When a jam is confirmed, the applet remembers the reported angle.
To recover, a fresh position must agree with the model. If the servo has
moved more than 14% of its calibrated range from the saved angle, recovery
is immediate. Otherwise, fresh positions must agree with **both** model
and demand for more than two seconds. Disagreement or loss of valid
feedback restarts this recovery timer.

This prevents a brief sweep through a stationary jam from clearing it
and lets a servo already at its target recover without further movement.
If the jam slips by more than the tolerance and sticks again, a model
crossing can still clear it immediately.
A slow sweep or pause within tolerance for over two seconds can still
clear the jam. If the command then moves away, detection starts again.

Feedback is invalid if the position is missing, non-finite or older than
one second. While monitoring a valid tilt PWM, the applet warns when a
connected servo loses valid feedback. A disconnect requires more than two
seconds of continuous invalid feedback and completion of initial settling.
If the servo has never reported during monitoring, the warning comes at
confirmation. Loss of a previously valid stream therefore usually takes
about three seconds from the last sample to confirm.

The applet resets its model and failure timers at startup and on arming or
disarming. It also holds them in reset while disarmed with safety engaged.
It allows a full servo-range travel time before checking position errors.
A missing or non-positive tilt PWM resets detection for that servo even
when feedback is missing.

With valid PWM, the model continues to slew during feedback loss. If feedback
returns before a failure is confirmed, the applet restarts the model at
the current PWM and allows a full settling period. After a confirmed failure,
it checks returning feedback against the existing model. A confirmed jam
retains its saved angle even through a disconnect. For a disconnect
without a previously confirmed jam, a fresh position within model
tolerance clears the fault immediately.

A gap over 100 ms between callback starts normally resets detection.
The applet can maintain an existing shutdown across one isolated gap of
101–119 ms for a confirmed stuck servo if both positions remain valid and
the other servo is healthy. It must still renew within 120 ms of the previous
override. A late callback cannot start a shutdown or renew one for a
disconnected servo.

The applet releases the override and resets even a confirmed failure after
two consecutive gaps over 100 ms, a gap of at least 120 ms, or more than
100 ms spent in the callback up to the override check (including the PWM
lookup). Attempting to renew the same motor's override after 120 ms or
more also resets detection unless the previous callback deliberately
withheld renewal as described below. Letting an override expire because
the other servo has a new pending error does not itself reset detection.
The timing check and the output write are separate operations.
With 1000–2000 µs endpoints, confirming a stuck servo again takes about
four seconds of timely updates.

The applet allows shutdown while armed in VTOL mode. On leaving VTOL
mode it waits until it observes unassisted forward flight. Shutdown is then
allowed if assistance resumes. Plane can briefly report assistance off when
entering a forward-flight mode, so shutdown can resume during the physical
transition. At startup, on arming and after a timing reset, the applet
requires a new observation of VTOL mode or unassisted forward flight.

While disarmed, the applet monitors servo movement when the safety switch is
off. Once armed, it assumes the servos are active regardless of the reported
safety state. This permits detection on stock Plane 4.7 on boards without a
safety switch. Re-engaging safety while armed leaves detection active.

Both servo results are checked before acting. If both servos have failed or
the other servo is still settling, the applet releases any existing override.
A single pending position error on the other servo blocks starting or
renewing a shutdown. A bad sample or normal travel after a step command
can cause this error if the servo is ahead of the model but still short
of demand. The stopped motor can run again until the model catches up.
If the stopped motor's servo is disconnected, the applet releases the
override immediately. If it is stuck, the applet lets
the override run to its deadline. Recovery of the other servo before that
deadline allows renewal. If recovery coincides with expiry, the applet
releases the override but retains the confirmed fault provided the previous
callback withheld renewal and started at most 100 ms before this check.
After releasing an override, the applet waits more than 120 ms before
issuing another, even on the same side.

The applet requests a 120 ms override at `Q_M_PWM_MIN`. This allows one
extra 20 ms update period beyond the normal 100 ms gap limit. The flight
controller counts main-loop iterations to expire the override if renewal
stops. Position recovery, disarming or leaving an eligible flight mode
releases it. A zero timeout still writes a PWM value, so the applet passes
the current output to avoid reapplying a stop after expiry.

This applet is intended for aircraft that can remain controllable with one
of these motors stopped. It does not command a landing or change flight mode.
Poor scheduling deliberately suspends failure protection while detection
recovers; it cannot provide continuous protection when scripting is stalled.

## Messages and logging

On initialization, `SRVFAIL: <name> servo <channel> motor <channel>` reports
both output pairs in either mode. With `REPORT_ONLY = true` the applet also
prints `SRVFAIL: REPORT_ONLY enabled`. The separate warning
`SRVFAIL: report only until disarmed checks pass` means the aircraft is
armed and this instance has yet to pass its checks while disarmed.
Failure messages use the names from the table.
If setup fails, the pre-arm message says `SRVFAIL: setup incomplete; see Messages`.
The Lua error in the ground station's messages identifies the configuration problem.

`SCHK.channel` matches the zero-based `CSRV.Id` and the flown script.
For example, compare `SCHK[14].expectedPos` with `CSRV[14].Pos` and the
angle commanded by `RCO2.C15` for output 15. The model angle can be NaN
during settling or feedback loss. `SCHK.connected` records whether feedback
is valid. `SCHK.state` is 0 for inactive or settling, 1 for active, 2 for
stuck and 3 for a confirmed disconnect. State 1 includes pending position
errors, which block shutdown of the opposite motor. State 2 or 3 can persist
with valid feedback while the applet checks for recovery.

`SFD.allowStop` records flight mode eligibility only. It can be true even
in report-only mode. `SFD` also logs VTOL and assistance status and the
interval between callback starts in milliseconds (`Dt`). A zero interval
is logged when there is no previous start time. Check the motor output
log to see when a stop was commanded.

## Automated tests

The Plane CI workflow runs both tests in SITL using ArduPilot's Lua
interpreter. With an existing SITL Plane build, run them from the repository
root with:

```sh
Tools/autotest/autotest.py test.QuadPlane.ServoFailDetectRegression test.QuadPlane.ServoFailDetect
```

`ServoFailDetectRegression` runs deterministic cases with simulated time,
telemetry and motor outputs, using the firmware's native `uint32_t` timestamps
and number representation. It tests the unedited applet with only Plane 4.7's
shared telemetry timestamp. It also covers scheduling gaps, fault combinations,
telemetry loss, mid-transition jams, recovery, fast servo motion, report-only
operation, mode and safety gating, calibration, channel validation and timer
rollover. Each case runs many simulated updates in one callback, so this
test uses a higher instruction budget.

`ServoFailDetect` uses the real telemetry and motor-output bindings with the
normal instruction budget. It checks that shifted telemetry slots prevent
arming and that correcting the slots allows arming. On the armed, stationary
QuadPlane it checks individual and simultaneous failures,
position loss while circuit-status frames continue, recovery, override expiry
while callbacks are paused, and resumption without a shutdown pulse.
It also restarts Lua in a simulated hover, checks that a reported fault
leaves both motor outputs running, and verifies that shutdown works after
landing, passing the checks and arming again. A second restart at idle
verifies that an existing shutdown expires even when the fault persists.

The fixture derives position from `SERVO_OUTPUT_RAW` and injects CAN
feedback. It does not receive outbound DroneCAN servo commands or simulate
a transition with a jammed tilt. The tests do not validate aircraft
controllability after a servo failure or replace calibration and testing on
the aircraft.
