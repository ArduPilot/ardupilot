# Mission storage

## Acceptance criterion for internal storage

**Legacy-representable missions must incur zero additional persistent storage overhead.**

For every mission that the legacy format can represent exactly, the new
implementation must be able to store the same commands in the same order
using at most `4 + 15 × N` bytes, where N includes the home record. Count
all mandatory headers, indexes, checksums, alignment, reserved space and
allocation overhead. The bound applies per mission, including short missions
and the worst case, regardless of the average savings across a test corpus.
Measure firmware size and RAM separately.

An existing valid mission must survive a firmware upgrade without a rewrite
or re-upload. Preserve its stored values, including values already quantised
by older firmware. Precision discarded during an earlier upload cannot be
recovered. Keep the legacy writer available for new missions that fit the
legacy representation. An edit history must not leave persistent overhead
that reduces achievable legacy capacity.

## Compatibility across firmware changes

Legacy firmware locates record i at byte offset `4 + 15 × i`. Packing
consecutive records 14 bytes apart breaks that contract. Keeping one byte
of padding preserves the stride but saves no space, and the field layout
must still match. Never label an incompatible layout with the legacy
`0x65AE` header. A distinct version prevents old readers from interpreting
the wrong bytes, but existing firmware clears an unrecognised mission.

For two-way compatibility, keep the original header, home location, record
layout and stride for every legacy-representable mission, including after
editing it. Test by uploading on old firmware, booting and editing on new
firmware, then booting old firmware and downloading the edited mission.
Also test an upgrade and downgrade with no edits. Compare non-home records
and the count, allowing home to be refreshed normally.

A mission area whose version word this firmware does not know is left alone
at start up, because newer firmware may own it. Pre-arm reports it, and a
clear or the start of a whole upload replaces it with an empty mission.

Any future compact format or extension requiring different interpretation
needs a separate compatibility decision. A reader for legacy data only
solves the upgrade direction. Do not automatically convert a legacy mission
on boot or on an ordinary edit.

Changing `BRD_SD_MISSION` between internal flash and a microSD file keeps
the mission but not its extension values. A new file is seeded from the
internal area, where extensions sit at a different place than in the
file, so an item that used them reads back with its base values. Writing
the mission again restores them. Returning to the previous setting finds
the original mission and its extensions intact. At `BRD_SD_MISSION=64`, the file area
remains 65,535 bytes so earlier readers find the table at the same offset.

### Limits

| Limit | Value | Where | Widening needs |
| --- | --- | --- | --- |
| Commands including home | 32,767 | `MIS_TOTAL` is `AP_Int16` | a wider parameter and saved count |
| Table item number | 15 bits (32,767) | entry `item_block` | a new entry format |
| Table entries | 65,535 | uint16 in the trailer | a new trailer |
| Index lists | 16 items, uint16 indices | `AP_MISSION_INDEX_LIST_MAX` | |

A write that would exceed the capacity of the area is refused before
anything is changed. Extensions never reduce the number of items, see
"Items without their exact values".

## Layers

Flight code and the MAVLink protocol code see only `AP_Mission` and
`Mission_Command`. Everything below is private to the mission library:

```text
AP_Mission              commands, navigation state, upload transaction
AP_Mission_Storage      records, header, extensions
AP_Mission_Backend      a byte area: size, read, write
  AP_Mission_InternalBackend   StorageManager: internal storage, or a
                               microSD file of up to 64 KiB held in RAM
```

`AP_Mission_Storage` addresses records at `4 + 15 * i` and locates the
extension table from the end of the area.

`AP_Mission_Table` holds the extension entries. It reads only the 8-byte
trailer at start up, however large the mission is. "Storage and integrity"
describes its layout.

### Whole-mission scans

With `AP_MISSION_INDEX_ENABLED`, callers do not loop over commands.
`AP_Mission_Index` keeps a small index
of what the mission contains (counts of the commands the arming checks ask
about, the positions of up to `AP_MISSION_INDEX_LIST_MAX` DO_LAND_START and
DO_RETURN_PATH_START commands, the shortest landing leg, zero-altitude
takeoffs, terrain-relative items). `AP_Mission` answers `find_item()`,
`find_zero_alt_takeoff()` and `shortest_land_leg_m()` from it with FOUND,
NOT_FOUND, PENDING or FAILED. It reads items through a callback, so it
has no storage of its own and is unit tested without a vehicle.
Without the option, the same queries read the commands one at a time, as
before, and are never PENDING or FAILED.

The index is built by the `update_mission_index` scheduler task, which
reads items until its time budget is spent (`AP_MISSION_INDEX_DISARMED_US`,
or `AP_MISSION_INDEX_ARMED_US` when armed; the clock is checked every
`AP_MISSION_INDEX_STEP_ITEMS` items), so no single call reads much of the
card. Every single-item write adjusts it, reading the item it replaces
first, and rechecks the landing leg that item ends. Init, clear, a
committed upload, and a truncate below the built position restart the
build.

While the build is incomplete, pre-arm reports "Mission is being
indexed". The shortest landing leg is only reported once every item has
been seen, because a partial minimum is not an answer.

An item that cannot be read is a failure, not waiting. It is retried (once a
second, three times), reported as "Mission item N unreadable" at arming, and
retried every five seconds, so the index recovers when the card does.

More than `AP_MISSION_INDEX_LIST_MAX` DO_LAND_START or DO_RETURN_PATH_START
commands cannot be listed. That is not a failure: the search for a landing
sequence or return path scans the mission instead, as it does without the
index.

The build runs from a 20 Hz scheduler task in `AP_Vehicle`. It uses a few
hundred bytes of RAM and nothing in storage.

Flight code does not wait for the index. The searches for a landing
sequence or return path scan the mission while it is incomplete, or when an
item cannot be read. Plane RTL therefore searches once, as before, and
DO_LAND_START, DO_RETURN_PATH_START and Copter's AUTO RTL report that
nothing was found only after a complete search.

## Command extensions

Missions with a legacy equivalent retain the original header and records.
An item that needs more precision than its record holds gets an entry in
the extension table, described under "Storage and integrity". The command
ID in the record selects the layout of the entry and the values it may
hold. An entry that does not match its command is ignored, and is left in
place. Firmware that does not read the table falls back to the legacy values
of every item. Extensions are compiled in with `AP_MISSION_EXTENSIONS_ENABLED`,
which is on in SITL and Linux builds and off on flight controllers unless a
board or the custom build server enables it. The mission index
(`AP_MISSION_INDEX_ENABLED`) is on in SITL, Linux builds and for boards with
more than 1 MB of flash.

### Items without their exact values

An item which firmware without extensions accepts is accepted in every
build. Its record is the one that firmware writes, and an extension only
adds what the record does not hold. When the exact values are not kept, the
item is flown and downloaded from its record, as it is by firmware without
extensions. That happens in these cases:

- A value is out of the range which the extension of its command may hold.
- There is no room for the extension of an item being written. A single
  item does not take the space of the others. An upload which replaces every
  later item can, starting from the last, because those are written next. If
  that upload is then cancelled, the items which lost their extensions keep
  their legacy values, and no message is sent.
- A new record needs the space of the table. The extensions of the last
  items are dropped. That only rewrites the trailer, moves no entry and
  leaves the items uploaded first exact.

An item which is replaced leaves its old entry in place, so that the rest of
the table does not move. If the record is unchanged but has no extension any
more, the entry's check is changed so that it is not found. A later item
takes over an unused entry just before its own place, and the others are
removed in one pass when their space is needed.

Older firmware can store a long mission over the entries and leave the
trailer. If a shorter mission follows, the table is loaded with whatever is
there. The first change after start up therefore checks that the entries are
in order. If they are not, it removes every entry which does not match its
record. That check reads each entry once.

The first loss in each upload
sends "Mission: some exact values were not stored". Writes from scripts and
from vehicle code share one message until the next upload.

The extension of a wide location record with a nonzero p1 is the exception.
That record cannot be read without it, so it is never dropped, and the item
is refused if it does not fit.

`Tools/autotest/mission_storage_master.py` compares the answers, downloads
and records of a build with those of unmodified firmware for each command.

### Optional location parameters

The command-specific mask in `location_default_mask()` controls both NaN
acceptance and storage. For opted-in commands, type-specific bits 0 and 1
encode default parameters 4 and 3 respectively. Packed location bit 1 can
also encode default parameter 2 on narrow IDs. It remains dedicated to
required p1 on wide IDs. Never opt in a field that already owns its bit.

WAYPOINT, LOITER_UNLIM, LAND, TAKEOFF and VTOL_TAKEOFF use the parameter 4
flag. VTOL_LAND also uses parameter 3. ARC_WAYPOINT uses all three flags.
LAND uses its second type-specific bit for explicit yaw zero, retaining
the old direction encoding on unmarked records. LOITER_TURNS keeps both
scaling flags. These defaults need no extension and do not change which
parameters the vehicle executes.

### Altitude

Records hold altitudes in whole centimetres. With extensions, an uploaded
altitude is rounded to the nearest centimetre, so 36.576 m (120 ft) is flown
and downloaded as 36.58 m. Without extensions it is truncated towards zero as
before, to 36.57 m. An altitude never needs an extension.

### NAV_WAYPOINT

Plane stores its legacy integer acceptance and pass-by distances in the
low and high bytes of p1. Each is capped at 255 metres. Other vehicles
keep whole seconds of hold time. A waypoint with only these exact values
uses 15 bytes. Yaw zero takes no extra space. Default yaw (NaN) uses
type-specific bit 0 in the location flags. Older readers report both as
zero. A surviving default-yaw bit remains meaningful even when an entry is
ignored.

If any other parameter would change, preserve four float32 values in two
blocks. Plane uses the full acceptance and positive pass-by distances.
Negative pass radii round-trip but request no Plane pass-by offset. They
do not implement a counter-clockwise orbit. Copter, Rover and Sub time
waypoint holds in milliseconds. Rover retains the legacy no-hold behaviour
for p1 above INT16_MAX. Otherwise unsupported fields, including yaw, are
retained for download only. The extension holds finite hold and
acceptance values from 0 to 65,535, finite signed pass distances up to
65,535 metres in magnitude, and finite or default yaw.

### LOITER_TURNS

The legacy turn count, scaled radius, direction and exit flags are written
as before. If the decoded turn count and radius match the uploaded floats
exactly, that item requires no extension. The extension holds finite
turn counts from 0 through 255 and signed radii up to 65,535 metres in
magnitude. Existing vehicle limits and default radius behaviour still apply.

### LOITER_TIME

The base holds whole seconds and direction. Legacy firmware reports a
radius of +1 or -1. The extension retains fractional seconds and the signed
radius as MAVLink floats whenever the legacy round trip would change them.
This includes an explicit zero radius. The extension holds durations from 0 to
65,535 seconds. Vehicle timers round to milliseconds. Plane uses the radius
for its orbit and keeps the configured default for magnitudes up to one
metre. Copter and Rover retain their hold behaviour.

### Additional precision

| Command | Fields preserved when legacy encoding loses precision | Extra bytes per affected item |
| --- | --- | ---: |
| NAV_SPLINE_WAYPOINT | Hold seconds | 12 |
| NAV_LOITER_UNLIM, NAV_LOITER_TO_ALT | Radius magnitude, with direction in the base record | 12 |
| NAV_ARC_WAYPOINT | Angle magnitude, with direction in the base record | 12 |
| NAV_TAKEOFF, NAV_LAND | Minimum pitch or abort altitude | 12 |
| NAV_SCRIPT_TIME | Command number, timeout and two floating-point arguments | 24 |
| NAV_ATTITUDE_TIME | Duration, roll, pitch and yaw | 24 |
| DO_GIMBAL_MANAGER_PITCHYAW | Pitch, yaw and both rates, including unset values | 24 |

The trailer costs 8 bytes only when at least one extension is present. Single magnitudes occupy the first float and reserve the second
as zero. Copter times spline holds and attitude commands in milliseconds.
Plane uses centidegrees for takeoff pitch and centimetres for abort altitude.
Storage precision does not add support for a command to another vehicle.

Script arguments in x and y are stored in signed 16 bits. The two floating
arguments fall back to half precision. The record of a gimbal command
selects angles or rates, and exact values refine it. An unspecified (NaN)
angle or rate is only accepted with extensions, and needs the other pair to
be complete. Retract and neutral can omit both. Such a record has an invalid
pitch when the angles are not specified, which selects rates.

### Defined fields retained for download

The following extensions preserve MAVLink values for editing, even when
the vehicle ignores them. A successful upload does not add vehicle support
for these actions. In particular, a stored fence mask does **not** select
which fences are enabled or disabled. The existing handler continues to
use its configured fences and floor policy.

| Command | Additional fields |
| --- | --- |
| NAV_LOITER_UNLIM, NAV_LOITER_TO_ALT | Yaw or heading requirement alongside the radius |
| NAV_LAND, NAV_TAKEOFF | Landing mode or takeoff flags and numeric yaw |
| NAV_VTOL_TAKEOFF, NAV_VTOL_LAND | Transition heading or approach altitude and yaw |
| DO_GO_AROUND, DO_SET_ROI | Go-around altitude or ROI indexes |
| DO_DIGICAM_CONTROL, DO_SET_CAM_TRIGG_DIST | Shot ID or shutter interval |
| DO_MOUNT_CONTROL | p4, both int32 coordinates and mount mode |
| DO_FENCE_ENABLE, DO_AUTOTUNE_ENABLE, DO_VTOL_TRANSITION | Fence mask, axis or immediate flag |
| ROI location/none, camera zoom/focus, video start/stop, camera trigger distance | Unset selector versus device zero |

LAND and TAKEOFF keep the one-block scalar encoding for fractional p1
alone. A 1 in its second float signals a second block holding the option
and yaw. MOUNT_CONTROL uses one block for p4 and mode and one for the
raw coordinate bits. The other fields above share or use a single block.
No extension is allocated for values the base format already returns.
Reserved MAVLink slots are outside the round-trip guarantee.

### Scalar precision

Each affected item adds one 12-byte entry only when its base value would
change. The first float holds the original scalar in MAVLink units and
the other float is zero. The command ID identifies the field.

| Command | Wire field | Range of the extension | Base record |
| --- | --- | --- | --- |
| DO_GUIDED_LIMITS | p1 timeout | 0–65535 s | Whole seconds |
| DO_SET_RESUME_REPEAT_DIST | p1 distance | 0–65535 m | Whole metres |
| NAV_ALTITUDE_WAIT | p3 wiggle interval | 0–255 s | Whole seconds |
| NAV_PAYLOAD_PLACE | p1 descent limit | 0–655.35 m | Whole centimetres |
| DO_ENGINE_CONTROL | p3 height delay | 0–655.35 m | Whole centimetres |
| DO_SET_ROI_WPNEXT_OFFSET | p7 yaw offset | −327.68–327.67 degrees | Signed whole centidegrees |

Base values are truncated, so a guided timeout or script timeout of less than
a second becomes zero in the record, which is unlimited.
The pitch and roll offsets in p5 and p6 are integers on MISSION_ITEM_INT.

### Scalar execution

When extensions are enabled, each consumer uses the stored scalar if
available and the base field otherwise. This changes execution of
fractional commands without changing the record or table layout.

- Copter, Rover and Sub apply guided timeouts in milliseconds, rounding
  positive fractions of a millisecond up. Zero remains unlimited.
- Plane uses the fractional altitude-wait interval for the time-to-altitude
  check and the elapsed-time threshold. A running wiggle finishes before
  another can start. The mission update rate also limits timing resolution.
- Copter and QuadPlane use the payload descent limit in metres. Plane
  passes engine start height to the engine controller in metres.
- AP_Mission retains a floating-point rewind distance in metres and
  passes the yaw offset in degrees to the mount.

The precision of the stored command does not imply equivalent sensor or
actuator resolution. Copter GuidedTimeoutPrecision measures the guided
leg duration. Plane AltitudeWaitPrecision measures elevator cycles at a
5.5 s setting to distinguish them from the 5 s of the record. Copter
ResumeRepeatPrecision checks the distance set by the command handler.

Run `Tools/autotest/mission_command_audit.py build/sitl/bin/arduplane plane.csv`
from the repository root with MAVLink 2 enabled, the pinned dialect XML
available and pymavlink installed. Select the matching model for another
vehicle with `--model quad`, `--model rover` or `--model vectored`.
Choose a free SITL instance with `--instance`. A run reports accepted
and rejected vectors, field changes and measured block sizes. An altitude
rounded to the nearest centimetre is not a change. Use
`--expect reference.csv` to fail on changes relative to an independently
reviewed result for that vehicle. A mixed upload is checked after reboot.
These disarmed storage tests do not demonstrate command execution.

### Location commands above 255

The storage codec can encode a one-byte tag, a 16-bit command ID and all
12 packed location bytes in a single record. No extension is needed for
zero p1. A nonzero p1 uses the first extension float (all uint16 values
are exactly representable), with the second reserved as zero. Bit 1 of
the location flags marks this extension as required. A missing required
entry causes a read failure. Existing 16-bit non-location records keep
their original layout.

MAV_CMD_CONDITION_GATE (4501) is accepted by the builds which execute it,
those of Plane with `AP_MISSION_CONDITION_GATE_ENABLED`. That is on in SITL
only and needs `AP_MISSION_EXTENSIONS_ENABLED`. Every other build answers
UNSUPPORTED to an upload, whichever message carries it, and refuses a mission
file which holds one.

After a change of firmware, a build which does not execute the command can
find a stored mission which holds one. It reports an unknown mission format,
as described below, because skipping the command would run the DO commands
after it at once.

Geometry 0 tests whether the aircraft has passed a plane through the
command's location perpendicular to the active leg. Parameter 2 selects
horizontal (0) or three-dimensional (1) projection and occupies a type-specific
bit. No extension is needed. As with other conditions, this delays subsequent
DO commands while navigation continues. A degenerate leg or unavailable
altitude leaves the condition unsatisfied.

**Legacy firmware has no substitute for this record.** It would skip the
item, so the version word of a mission holding one is `0x010065AE` instead of
`0x65AE`. Legacy firmware does not recognise it and clears the mission. This
firmware accepts either value in the builds which execute the command. Every
other build reports an unknown mission format, refuses to arm and leaves the
mission alone until it is cleared or replaced.

The marker is written before the first such record, in the same storage
area, by `AP_Mission_Storage::mark_wide()`. Nothing is written if that
fails. The storage area flushes in increasing address order, so the marker
(in the first block) reaches the medium no later than the record.

It is cleared only at start up, when no such record is left. Clearing it
while the mission changes could reach the medium before the removal of the
last record does, and a power loss between the two would leave a legacy
version word with the record, which legacy firmware skips. A marker left
behind is safe: it only loses downgrade compatibility until the next start up.

### Storage and integrity

Extension entries are kept at the end of the mission area, sorted by item,
so a mission with none has no overhead. The last 8 bytes are a trailer:
magic `MTB1`, a 16-bit entry count, a format byte and a CRC-8 of the
previous seven bytes. Entries run downwards from the trailer. Each is 12
bytes: a 15-bit item index with a high continuation bit, eight payload
bytes and a CRC-16 of the item's 15-byte base record, the index field and
the payload. Entries are in increasing index order, starting next to the
trailer, and lookup is a binary search. A later entry of an item is
checked together with the payload of its earlier entries, so blocks from
different writes are never combined. Four-parameter commands store
parameters 1 and 3 first, followed by parameters 2 and 4 in a continuation
with the same index. The item index retains all 15 bits.

An entry is used only while the base record it was written for is
unchanged. If older firmware edits an item, that item reads its legacy
values and every other item keeps its precision. A loiter costs 12 extra
bytes and a precise waypoint costs 24, plus 8 for the trailer. Plane SITL
fits 654 records with one extended loiter or 653 with one extended
waypoint, including home.

Start up reads only the trailer and ignores one that is malformed or that
claims room the records use. A missing, duplicate or damaged block, or
values the command cannot hold, are ignored and left in place. After an
interrupted direct write, an item reads as its old value, its new value or
its base record, never a mixture. The old value can be one from before the
last upload, if the item has the same 15 bytes again: a block that does not match the blocks
beside it is not used. An unreadable trailer is not the same as an empty
table. The table is then unknown, reads report an error and every change
to it (and every item write that could change it) fails until a reload
succeeds, so entries of other items are not lost.

When a table write fails, other items keep their entries. The exception is
the pass which removes unused entries: if a write fails there, the entries
which were not moved yet are lost, and those items read their base values.
When a write is torn (a power loss mid-entry), the damaged slot can hide
other entries from the search until the table is next rewritten. An item
then reads its base value, never a wrong one. Recovering a complete old or
new table needs an atomic replacement of the mission, which is not part of
this change.

An identical rewrite by legacy firmware is indistinguishable from no edit.
For example, uploading 1 turn at -370 m on old firmware can leave a prior
1.5 turns at -375.5 m active on upgrade. The same applies to editing an
item and later editing it back to its earlier bytes. CRCs detect changed
bytes, not user intent. Keep the same storage backend and size across
versions. The table is located relative to the end of that area. Changing
its size can orphan it. Direct item writes still lack crash recovery.

Run `Tools/autotest/mission_storage_compat.py OLD_PLANE NEW_PLANE` with
MAVLink 2 enabled. The test launches each executable on SITL instance 71
in the same temporary directory for each backend. It tests internal and
64 KiB SD storage, including the identical-rewrite limitation. The SD case
also flips a bit in one entry and verifies that only that item reverts.

Run `Tools/autotest/mission_storage_commands.py OLD_PLANE NEW_PLANE`
with MAVLink 2 enabled for mixed precision, legacy edits and downgrade.
Repeat with `--storage 64` for buffered SD. The internal case also
fills 655 slots with legacy-representable commands. `--mode refused` needs
a Plane built with `--define=AP_MISSION_CONDITION_GATE_ENABLED=0`, and
checks that it refuses MAV_CMD_CONDITION_GATE and a mission which holds one.
`Tools/autotest/mission_storage_master.py` compares what master and this
firmware accept, store and send back. The Copter
`SplineHoldPrecision` autotest exercises the hold in flight.

## Evaluating 14-byte waypoints

A two-byte slot header and a 12-byte packed location consume 14 bytes when
the packed parameter word (`p1`) is zero. Adding a two-byte word costs 16
bytes. Plane packs acceptance radius and pass-by distance into that word.
Copter uses it for waypoint delay. A waypoint with no delay on Plane can
therefore still require the larger encoding.

For a mixture of these two record sizes, each 14-byte item saves one byte
and each 16-byte item costs one extra byte. The savings must cover both
the larger records and any extra metadata. A separate two-byte offset per
14-byte item alone would bring its cost to 16 bytes.

A compact format can meet the criterion as an **optional** alternative.
Compute its complete footprint before committing to it. Retain the legacy
layout whenever the alternative exceeds the bound or the size is unknown.
Do not require a second complete copy in internal storage to keep using a
legacy mission. The 15-byte layout is used.

## Capacity example and verification

Plane SITL has 9,842 bytes of mission storage. A four-byte header and 655
records use 9,829 bytes, leaving 13 bytes. Record zero is home, leaving
654 mission commands. A hypothetical 16-byte layout for those 654 commands
would need 10,483 bytes including a 15-byte home and the same header.

For an illustrative eight-byte precision extension, replacing a compact
waypoint with a 15-byte loiter plus its extension costs nine bytes. At 655
total records, at most 74 such loiters fit alongside 580 compact waypoints
and home, assuming no extra metadata. This is a size estimate, not a
supported encoding or a measured result.

Verify the bound for each storage layout with empty, short, mixed and
maximum-length missions. Include all-zero and all-nonzero waypoint parameter
words, legacy loiters, 16-bit command IDs, and replacement followed by
reversion to legacy values. Check the stored footprint, mission count and
downloaded values after reboot. Verify that the first excess item is
refused without corrupting the stored mission. Plane's
`MissionInternalCapacity` test covers the basic waypoint capacity case.
