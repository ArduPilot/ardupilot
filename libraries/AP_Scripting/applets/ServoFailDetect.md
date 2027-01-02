# ServoFailDetect — Phoenix behaviour specification

## 1. Installation and pre-arm checks

Use this applet on a Phoenix QuadPlane with scripting, logging, auxiliary
arming checks and standard DroneCAN actuator Status feedback.

**Motor shutdown is disabled by default.** Leave `REPORT_ONLY = true` for
commissioning. Checks and reports remain active. Install
[ServoFailDetect.lua](ServoFailDetect.lua) in `APM/scripts`
on the SD card. Remove any other tilt failure detector and reboot on the ground.

### Phoenix failure policy

Phoenix is assumed to remain controllable with one tilt motor stopped.
Thrust from a wrongly positioned tilt can cause loss of control, and
stopping both motors can also cause loss of control. The applet cannot
tell where a tilt points after losing position feedback. It therefore
treats sustained loss as a fault even if the servo might still work.
Verify the aircraft assumptions separately before enabling motor stops.

The following rules apply while shutdown is enabled and the flight mode,
configuration and callback timing permit it.

| Situation | Action |
| --- | --- |
| Neither motor stopped | Start a stop only for a confirmed jam or sustained loss with a healthy opposite tilt. |
| Both sides uncertain before a stop | Keep both motors under flight controller control. |
| One motor already stopped | Renew that stop until its own tilt proves recovery, even if the other tilt becomes suspect, jams or loses feedback. |
| Stopped tilt recovers | Let its override expire. Before stopping the other motor, require a current fault, a healthy recovered tilt and evidence that the previous motor command has resumed. |

The applet never requests two stops at once. If assistance ends in
forward flight, the stop expires even if the tilt is still faulty.
Losing approval, a scheduling gap or a scripting restart can also
release a stop. If both tilts are then faulty, neither can authorise a
new stop when the flight mode permits one again.

If the previous motor PWM stays at minimum or cannot be read, the applet
blocks a switch indefinitely, even across disarm and rearm. A higher PWM
shows that the command has resumed. It cannot prove a physical motor
restart or available thrust.

### Output and parameter checks

Require Q_TILT_ENABLE 1, Q_TILT_TYPE 2 (vectored) and Q_TILT_FIX_GAIN 0.
Fixed-wing elevon mixing can move the tilts between callbacks outside
the yaw range. The applet does not support that configuration.
The `servo_config` table uses one-based output numbers. Phoenix uses
these assignments.

| Side | Tilt | Function | Motor | Function |
| --- | --- | --- | --- | --- |
| Left | 15 | 75 | 11 | 35 (Motor3) |
| Right | 16 | 76 | 13 | 37 (Motor5) |

Keep the left row first. Use four distinct outputs with tilt functions
75 (left) and 76 (right). At startup the applet reads SERVOx_FUNCTION on
the two motor outputs. They must select distinct motors from Motor1 to
Motor12. Q_TILT_MASK must select exactly those motors. For example,
Motor3 and Motor5 set bits 2 and 4, giving 20. The mask cannot tell
which motor is on the left. Verify the pairing during commissioning.

Calibrate each tilt with the measured angles at 1000 and 2000 µs, in that
order, even if the angle decreases with PWM. The default is linear from
−57.5° to +57.5°. Reload the script on the ground after editing.
Use normal motor PWM (Q_M_PWM_TYPE 0) with Q_M_PWM_MIN 1000 µs and both
motor outputs unreversed. The script reads each tilt's SERVOx_REVERSED
at startup and requires it to remain unchanged.
The applet checks these parameters at startup and during operation.
A change to any checked parameter while armed inhibits writes
until the disarmed checks pass again, even if the mask stays the same.
The applet must be the only writer of timed overrides on these channels.

Start with pre-arm approval withheld. While disarmed, including with safety
engaged, recheck both position ages after mode logging and parameter checks.
Withhold approval if the configuration or either position is invalid, or
if the update has taken over 100 ms. A timely update can restore approval.
The firmware retains the last approval until the script updates it. A script
loaded while armed can report faults but cannot stop a motor until a disarmed
check passes and the aircraft arms again. Pre-arm checks verify feedback
availability, not mechanical movement. Check both tilts before flight.

## 2. Position input

The applet reads the configured tilt outputs' zero-based slots
(14 and 15 by default). A valid position is finite and was received
at most 1000 ms ago.
The timestamp records reception at the flight controller. A bridge can
resend a cached angle in a new Status message. The applet cannot tell
this from a fresh measurement at the same position. Use a source that
reports only new measurements.

**Configure each tilt servo to send DroneCAN actuator Status at 50 Hz
(one report every 20 ms).** DroneCAN updates the telemetry slot on receipt.
The applet requests a callback every 20 ms and reads the latest position
and timestamp together. The two clocks are independent. A callback may
see the same report twice or miss an intermediate report.

File logging is independent of feedback. For example, the Phoenix setting
`LOG_FILE_RATEMAX = 5` limits CSRV to 5 Hz even with 50 Hz Status.
Use a CAN capture to measure the report rate for each actuator ID.

Only a change of position timestamp is a new observation, even when
the angle is unchanged. If two readings with one timestamp disagree,
the applet discards the conflicting evidence. Neither reading can
justify starting a stop. It waits for a distinct timestamp to count
a new position. Once it sees an expired sample, it rejects that
timestamp until it changes, even after a full millisecond clock cycle.
Elapsed times use unsigned arithmetic.

The applet uses last_position_ms() when available. Plane 4.7.x has only
last_update_ms(). On that firmware, any commanded position, current,
voltage, temperature or status flag on either slot, including zero,
latches an unsupported-input flag. Pre-arm checks fail and overrides
stay inhibited while flagged. Remove the other source and reboot.
The flag lasts for the script instance and the firmware caches the
extra fields until reboot.
On 4.7.x CircuitStatus and other mixed sources are unsupported. A writer of just
force, speed or duty cycle cannot be detected. Verify the source on the bench.

## 3. Position model and agreement

`update_model()` seeds `model_pwm` from the first positive PWM demand.
Each callback moves it towards demand by at most 500 µs/s times elapsed
time, including while position feedback is missing. Never overshoot.
`matches_demand()` is true when the reported position is within 14% of
that servo's calibrated travel (16.1° by default) of **either** model
or current demand. This allows a healthy servo to lag the command or
lead the model. During a large step, a healthy tilt between the two bands
can temporarily match neither. This prevents starting a stop on the opposite motor.

### Distinguishing yaw from a jam

Periodic yaw can put every position report just after a reversal, even
when the servo reaches every target. After a mismatch, track the range
of demands at every callback between fresh reports, including both
ends. Allow the 14% tracking tolerance around each observed demand.

A reversal can also fall entirely between Lua callbacks. Plane writes
the tilt before vectoring to function 41 (motor tilt), even if no
output is assigned to it. Include the full yaw range around that base,
accounting for output limits and reversal. The maximum offset as a
fraction of travel is
`Q_TILT_YAW_ANGLE / (90 + Q_TILT_YAW_ANGLE + Q_TILT_FIX_ANGLE)`.
With yaw disabled only the observed command band applies.

Allow a further `YAW_MARGIN_PERCENT` of calibrated travel outside the
yaw limits for position error and overshoot, plus a rounding step for
the float16 angle in DroneCAN Status. Apply the tracking and yaw
allowances separately. For example, Phoenix in hover with a 15° yaw
angle, 0° fixed angle and unreversed outputs can command roughly
1000–1286 µs. The default 2% margin extends this to 980–1306 µs.
A 1035 µs command also
covers 895–1175 µs with tracking tolerance. A report at 1244 µs can
therefore be consistent with unseen yaw, even if every sampled command
was 1035 µs.

Count a mismatching interval towards a jam only when both measured
positions are strictly below the entire combined range or both are
strictly above it. Consecutive intervals share a position and demand,
so the error must stay in the same direction. Otherwise restart the
timer at this report and stay suspect. A suspect servo cannot justify
stopping either motor.

**A real jam inside the yaw range can go undetected indefinitely.**
Plane suppresses yaw above Q_TILT_MAX. Omit the yaw allowance only
when both the previous and current base tilt exceed that threshold
by more than 120 ms of travel at the largest of Q_TILT_RATE_UP,
Q_TILT_RATE_DN and 90°/s. This leaves room for a turn between callbacks.
With the Phoenix rates and Q_TILT_MAX 75°, the cutoff is 85.8°.
At steady full forward tilt, a jam at 1850 µs against 2000 µs demand
then exceeds the 140 µs tracking tolerance.

Once the range moves clear, confirmation requires a fresh mismatch and
more than two seconds of consistent evidence. This check covers yaw
at the observed base tilt. It cannot reconstruct rapid changes of
base tilt or feedback delays between callbacks.
Verify the profile under load before enabling shutdown.

## 4. Health transitions

Only a healthy tilt can justify starting a stop on the opposite side.
Only a confirmed failure can justify stopping its own motor.

| State | Evidence and exit |
| --- | --- |
| Unknown | After reset allow one full model travel (2 s). Wait for a new valid position after settling. |
| Healthy | The latest valid sample matches. A fresh mismatch or invalid feedback immediately removes healthy status. |
| Suspect | A single fresh match restores health. Confirm stuck on a fresh mismatch after more than 2 s of continuous one-sided error as described above. |
| Missing | Invalid feedback interrupts mismatch timing. Confirm disconnected after more than 2 s continuously invalid, once settled. Normally about 3 s after the last report. On return evaluate the new observation. |
| Failed | Stay failed through feedback loss or further errors. Recover only after observing fresh positions agreeing with current demand for more than 2 s. Invalid feedback or disagreement interrupts recovery. |

Failure and recovery timers use the start times of the callbacks that
observe the evidence. Position timestamps determine sample age and whether
a report is new. A repeated sample cannot start or finish a position
transition. During recovery also cancel agreement if the command moves
out of tolerance between reports. A confirmed failure needs stronger
evidence to restore thrust because the model can pass through a jam.
Brief returns to demand can defer confirmation indefinitely. A jam held
near demand can recover and be detected again when the demand moves away.

Track the current evidence separately from a confirmed failure. While
recovering, a tilt cannot authorise a stop on the opposite side, even
if its reports already agree with the model. Keep the failure latched
until the stricter recovery check passes. A newly confirmed fault of
the other type updates the reported diagnosis.

Loss of feedback alone can stop a working motor. The other side can
authorise a new stop on feedback up to one second old.

**A stop can continue indefinitely after feedback returns.** If yaw moves
the command more than 14% of travel away from the measured position,
recovery restarts. This can happen at 50 Hz with ordinary servo lag,
or between reports even when each new sample matches demand.
Look for SCHK.state 3 with SCHK.evidence 1. This conservative rule keeps
a live stop in place when the command repeatedly crosses a real jam.

## 5. Scheduling and reset

Request a callback every 20 ms. Reset on startup, arm or disarm, or while
disarmed with safety engaged. Assume active when armed. Invalid or zero
tilt PWM restarts settling and cannot clear a confirmed failure or
release a live stop. Suspend writes after more than 100 ms between starts
or more than 100 ms within an update through the final parameter check.
If the previous callback wrote a stop, allow 101–119 ms between starts
to renew it. At the final check, a consecutive write still requires
less than 120 ms since the previous write.

On a timing reset discard the model, pending evidence and transition
history. Keep only failures confirmed before the delayed callback.
Discard new diagnoses and recoveries from an overrun and restart
settling and recovery.
For a previously confirmed failure, recovery or renewed fault confirmation
can run during settling. Require two seconds of timely operation, renewed
confirmation and a new match on the other side before resuming a stop.
If fresh reports start after settling begins, confirmation can finish
later. The motor can run during this interval.

## 6. Motor decision and reporting

Evaluate both servos before acting. Require armed, approved, correct mapping,
supported telemetry, timely execution and shutdown enabled. Allow shutdown
in VTOL. After leaving VTOL or resetting, require two consecutive
callbacks in unassisted forward flight with a fully forward tilt command
before allowing a stop in assisted forward flight. Use Plane's threshold
of 90° minus Q_TILT_WING_FLAP. The tilt can already meet this threshold
in VTOL with flaps, and the mode flags can briefly look unassisted on
entry to a forward transition. Never stop both.

Write 1000 µs to the selected motor. Before a first stop, check that
the opposite tilt's position is at most 1000 ms old and still matches
the current demand or slew model. A healthy status from before a command
reversal is insufficient. Once the stop is active, the other tilt can
neither release it nor take its place. Recheck the stopped tilt's
feedback on the callback that would complete recovery. A disputed
recovery keeps the original stop active.

Starting a stop requires current evidence of a confirmed fault. The two
telemetry slots are read separately. Before starting a stop or resuming
after a skipped write, read them again before the final clock check.
An advancing timestamp with the same position can support the decision
even if the report interval exceeds the callback interval. The healthy
side can also advance to a new position that still matches the demand
or slew model.
Two readings that miss the model and remain beyond the same end of
the demand range can corroborate a jam even if the angle changes.
If the new reading contradicts the jam, the healthy side no longer
tracks, or feedback returns after an outage, defer the stop. A new timestamp is
retained for the next callback, where it can count as one fresh report.
A corrected angle at the same timestamp is disputed until a distinct
report arrives. A backward timestamp is rejected. This avoids combining
one stale reading with a new one when both streams return between the
two reads.

For a disconnection, require more than two seconds of continuously valid
feedback from the other side before starting a stop. After a common
outage the first returning stream cannot immediately authorise a stop
on the other side. Repeated dropouts can delay or prevent a stop.
For a jam, recheck the failed side's position age too.
If it exceeds 1000 ms at the
final check, the jam cannot start a stop. Sustained feedback loss can
still qualify separately as a disconnection. Returning
feedback ends the evidence for disconnection. A fresh match to demand
or model, a report inside the yaw allowance or a loss of feedback ends
the evidence for a jam. In each case a new stop requires more than two
seconds of renewed evidence. For example, if both feedback streams
return, a yaw reversal can interrupt recovery on one side without
justifying a new stop on that side. After a stop expires, even a
previously confirmed jam can leave the motor running indefinitely if
the position is now consistent with yaw. Check this case when deciding
whether to enable shutdown.

Use a 120 ms timeout to cover a 100 ms callback interval plus one normal
tick. Otherwise write nothing and let the override expire. A scripting
restart in flight releases any existing stop as it expires.
Allow at least 240 ms from the last write before switching sides and
observe the previous motor PWM above 1000 µs after that interval.
Firmware measures expiry in main loop iterations. The last clock check
and output write are separate operations. If the script stalls between
them, the old override can expire and a delayed renewal can deliver
one more 120 ms stop pulse. A clock check after the write discards the
old stop evidence so that pulse cannot keep renewing without new
confirmation. Only the firmware can prevent the delayed pulse itself.

Report startup mapping, report-only operation, pre-arm errors, failures
and recoveries. After timing checks, SCHK logs the zero-based channel,
expected model angle, validity of the position and state (0 unknown,
1 healthy, 2 stuck, 3 disconnected, 4 suspect, 5 missing). SCHK.evidence
uses the same codes for the current observations. During recovery
SCHK.state can remain 2 or 3 even when SCHK.evidence is 1.
While the evidence is suspect, SCHK.ambiguous
indicates that the latest fresh mismatch restarted the timer because
the combined range failed the directional check. SFD logs mode
eligibility, VTOL, assist and callback interval. Eligibility alone does
not mean a motor was stopped.

## 7. Commissioning

Set `REPORT_ONLY = true` before loading the script. With propellers removed,
verify that each motor output drives the motor on the same side as its tilt
in `servo_config`. Verify each motor stops at 1000 µs. Check the direction
and calibration of each tilt across its full travel. Disconnect each feedback
source in turn and check that the pre-arm message names the correct channel.
If there is a bridge, interrupt the sensor input upstream of it while
leaving the bridge powered. Check that valid positions stop arriving
when measurements stop. Some bridges, including AP_Periph configurations,
can keep transmitting a cached angle for several seconds. Do not enable
shutdown with such a source.

Check the stream settings on both servos. For example, the Phoenix
Hitec MD950 on node 20 used `ServoID = 16`, `STREAM_MODE = 1` and
`STREAM_TIME(ms) = 20` (50 Hz). Verify 50 Hz on each actuator ID under
representative load and check for gaps. Use SFD.Dt to check how often
Lua runs.

### Check the tilt command profile

The Phoenix flight logs used Q_TILT_RATE_UP 80°/s, Q_TILT_RATE_DN 16°/s
and Q_TILT_YAW_ANGLE 15° with Q_TILT_FIX_ANGLE 0°.
The applet reads the yaw and fixed angles without requiring specific
tuning values. Plane can raise the forward tilt rate to at least
90°/s in manual or unassisted forward flight, and adds yaw vectoring after
limiting the base tilt rate. Check the resulting PWM commands on both sides.

1. Verify Q_TILT_FIX_GAIN is zero. Record Q_TILT_MAX, the aircraft's tilt
   rates, yaw angle, fixed angle and wing flap angle. Confirm the report-only
   startup message. Exercise normal transitions in both directions, reversals
   and yaw inputs across the intended operating range in report-only flights.
2. For each tilt, compare the output PWM (RCO2.C15 and RCO2.C16 by default),
   measured angle (CSRV.Pos) and model angle (SCHK.expectedPos). Convert
   PWM to degrees using that row's calibration. CSRV.Id and SCHK.channel
   are zero-based. Check SFD.Dt for callback gaps over 100 ms.
3. Check both extremes of yaw at constant base tilt, including abrupt
   reversals. Compare the measured excursions beyond the calculated
   yaw limits with `YAW_MARGIN_PERCENT` (2.3° at the default calibration).
   Check under representative loads and supply voltages. Increase the
   margin if necessary and repeat the tests. A larger margin masks more
   jams. With the propellers removed, inject representative stationary
   feedback errors at hover, intermediate and fully forward tilt,
   including above Q_TILT_MAX. Check that critical jams still reach
   state 2 in time. Leave shutdown disabled if either check fails.
4. Check that each healthy tilt returns to SCHK state 1 after each manoeuvre.
   Investigate repeated SCHK.ambiguous flags, suspect intervals (state 4) approaching two seconds
   outside both 14% bands, missing feedback (state 5), or repeated resets.
   A stuck or disconnected diagnosis (state 2 or 3) on a healthy tilt
   rules out enabling shutdown until the cause is resolved and retested.
5. In SITL or on a propeller-free test stand with the monitor active,
   interrupt one feedback stream long enough to confirm a disconnection.
   Restore it during repeated yaw reversals.
   Check that state 3 clears after the command settles and fresh reports
   agree for more than two seconds. Repeat on the other side. Leave
   shutdown disabled if continued yaw could hold a stop too long.
6. On the test stand with propellers removed, exercise the motor stops
   with `REPORT_ONLY = false`. Lose both streams together and verify
   neither motor stops. Restore both, then interrupt one until its motor
   stops. Interrupt the second stream and verify the first stays stopped
   and the second continues running. Restore the first stream and check
   recovery and the actual motor restart before the second motor stops.
   Repeat with the sides swapped. Check output PWM and physical rotation.
7. Return to `REPORT_ONLY = true` on the ground if any check fails.
   Repeat commissioning after changes to tilt tuning, output
   assignments, servos or feedback timing.

## 8. SITL verification

Run the regression and CAN tests on a Plane SITL build with
`Tools/autotest/autotest.py test.QuadPlane.ServoFailDetectRegression,ServoFailDetect`.
The regression suite exercises reversals at 16, 80 and 90°/s, periodic
yaw and recovery at 50 Hz. It also tests deliberately slow feedback.
The CAN test sends 50 Hz Status per tilt with file logging limited to
5 Hz. It counts distinct position timestamps read by the applet over
three seconds, allowing for scheduling jitter.
