# Mission storage prototype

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

### Downgrading with a large SD mission

Legacy firmware at `9e50c6f53f` and `85c7498257` uses at most 65,535 bytes
of `mission.stg`. After the four-byte header, at most 4,368 complete
15-byte records fit, including home. If the saved count exceeds that
capacity, these readers set the active count to zero in RAM. They do not
execute a shortened route. Back up the mission before downgrading. To use
it on older firmware, upload a compatible mission within that reader's
capacity.

This is an accepted downgrade limitation. The paged backend supports up
to 32,767 records including home at 480 KiB without extensions. The legacy
reader's ceiling imposes no requirement to cap future SD mission sizes.

Verify 4,368 and 4,369 records at both 65 and 480 KiB. With the same card
and setting, downgrade and upgrade without edits, then compare the saved
count, non-home records and extensions with the original. Repeat on separate
copies with a legacy clear and replacement. The upgrade must respect those
changes and must never revive the previous route.

`mission_storage_downgrade.py` does this against an unmodified reader
(209b64a354). At 4,368 records both sizes load, downgrade and upgrade
return the same mission, and a legacy clear or replacement persists. At
4,369 the older reader loads nothing and the upgrade restores the whole
mission with no edits, and a legacy replacement persists. **A legacy clear
of an oversized mission does nothing:** that firmware has an empty mission
in RAM and saves no change, so the original reappears on upgrade. Clear
or replace it on firmware which holds it before downgrading.

### Limits

| Limit | Value | Where | Widening needs |
| --- | --- | --- | --- |
| Commands including home | 32,767 | `MIS_TOTAL` is `AP_Int16` | a wider parameter and saved count |
| `MISSION_COUNT` | 65,535 | uint16 on the wire | not the limit: `MIS_TOTAL` is |
| Partial update range | int16 endpoints | `MISSION_WRITE_PARTIAL_LIST` | a different message |
| SD area | 480 KiB | `AP_MISSION_PAGED_MAX_KB` | with the above |
| Records in the area | 4 + 15 n bytes | 32,767 leaves 11 spare | |
| Table item number | 15 bits (32,767) | entry `item_block` | a new entry format |
| Table entries | 65,535 | uint16 in the trailer | a new trailer |
| Journal counts | uint16 | `Journal` | a new journal format |
| Index lists | 16 items, uint16 indices | `AP_MISSION_INDEX_LIST_MAX` | |
| File offsets | below INT32_MAX | signed seek, checked before narrowing | |

At 480 KiB 32,767 records fill the area but for 11 bytes, so no extension
fits; 32,766 with one 12-byte entry and the trailer fit. A 32,768th record,
an extension that does not fit, a table past 15 bits or 65,535 entries is
refused before anything is written, and the old mission is untouched
because a replacement is staged first. `test_stage` tests each boundary.
Nothing above 32,767 is built. Going beyond needs an authoritative count,
addressing for large missions and a downgrade policy.

## Layers

Flight code and the MAVLink protocol code see only `AP_Mission` and
`Mission_Command`. Everything below is private to the mission library:

```text
AP_Mission              commands, navigation state, upload transaction
AP_Mission_Storage      records, header, extensions, journal
AP_Mission_Backend      a byte area: size, read, write, flush
  AP_Mission_InternalBackend   StorageManager: internal storage, or a
                               microSD file of up to 64 KiB held in RAM
  AP_Mission_FileBackend       microSD file of more than 64 KiB
```

`AP_Mission_Storage` addresses records at `4 + 15 * i` and locates the
extension table from the end of the area, whichever backend it sits on. Its
durability barrier is `flush()`: every earlier write is on the medium
when it returns.

`AP_Mission_Table` holds the extension entries. It reads only the 8-byte
trailer at start up, however large the mission is. "Storage and integrity"
describes its layout.

### Paged microSD file

`FileBackend` keeps four 4 KiB pages in RAM (`AP_MISSION_PAGE_SIZE`,
`AP_MISSION_CACHE_PAGES`), whatever the file size, so a 480 KiB mission
needs about 16 KiB. Page size sets the cost of a whole-mission scan, which
vehicle code does in pre-arm checks. Each miss waits for the IO thread and
costs about 1.5 ms on hardware, so a 16000-item scan is about 235 misses
with 1 KiB pages and about 60 with 4 KiB pages.
It is write-back. Only the IO thread
touches the file:

- A caller that misses asks for the page and waits for the IO thread, for
  at most `AP_MISSION_MISS_TIMEOUT_MS`, then gets a failure. It never
  waits on the filesystem lock.
- The page table lock is not held across file access. Dirty pages are
  written from a copy, so callers can keep editing.
- The IO thread writes dirty pages once nothing has written to the file
  for `AP_MISSION_WRITEBACK_IDLE_MS`, so an edit is on the card within a
  fraction of a second of the last one. Neither SITL nor ChibiOS flushes
  the cache on reboot, so a longer delay would lose the end of an upload
  or a Lua edit that was followed by a power cycle.
- The IO thread syncs once no dirty page is left, and reads ahead on a
  forward scan, never past the end of the file.
- `flush()` returns true only when every write made before it has been
  synced successfully. It waits for a sync that was already running when
  it was called, since that sync may not have covered the caller's writes,
  and returns false if a write or sync fails meanwhile or on timeout.

### Whole-mission scans

Callers do not loop over commands. `AP_Mission_Index` keeps a small index
of what the mission contains (counts of the commands the arming checks ask
about, the positions of up to `AP_MISSION_INDEX_LIST_MAX` DO_LAND_START and
DO_RETURN_PATH_START commands, the shortest landing leg, zero-altitude
takeoffs, terrain-relative items). `AP_Mission` answers `find_item()`,
`find_zero_alt_takeoff()` and `shortest_land_leg_m()` from it with FOUND,
NOT_FOUND, PENDING or FAILED. It reads items through a callback, so it
has no storage of its own and is unit tested without a vehicle.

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

Two conditions are failures, not waiting:

- An item that cannot be read is retried (once a second, three times),
  reported as "Mission item N unreadable" at arming, and retried every
  five seconds, so the index recovers when the card does.
- More than `AP_MISSION_INDEX_LIST_MAX` DO_LAND_START or
  DO_RETURN_PATH_START commands cannot be listed. Pre-arm names the
  command ("Over 16 DO_LAND_START items") and a search warns and finds
  nothing, rather than choosing among a partial list.

The build cannot run on the IO thread, because the file backend waits for
that thread, so `AP_Vehicle` runs it from a 20 Hz scheduler task. How long
a 16000-item mission takes to index after boot or after a whole-mission
replacement depends on that budget and has not been measured on hardware
with the time-boxed build. The index uses a few hundred bytes of RAM and
nothing in storage.

An RTL or return-path request made before the index is complete is
retried. Plane RTL does not record the landing sequence check as done
while the index is pending, so it switches to the landing sequence or
return path on the loop after the index completes. The MAVLink commands
DO_LAND_START and DO_RETURN_PATH_START answer temporarily rejected while
pending, and Copter's AUTO RTL entry, which is attempted once, reports
that the mission is being indexed instead of that no landing sequence was
found.

Reading the card on the calling thread was tried on hardware and stalled
the main loop on the filesystem lock held by the IO thread, enough for
the watchdog to reset the board during a large upload.

SITL runs the file access on the calling thread
(`AP_MISSION_PAGED_SERVICE_INLINE`), because its clock only advances while
the main thread runs. The redo image `mission.stg.redo` is still written
on the calling thread, so the SD journal stays SITL-only until it goes
through the IO thread as well.

## Command extensions (SITL prototype)

Missions with a legacy equivalent retain the original header and records.
An item that needs more precision than its record holds gets an entry in
the extension table, described under "Storage and integrity". The command
ID in the record selects the layout of the entry and the values it may
hold. An entry that does not match its command is ignored, and is left in
place. An older prototype that does not read the table falls back to the
legacy values of every item.
A mission with CONDITION_GATE uses a separate header policy described below.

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

### Original altitude on download

For a stored mission location, execution uses the same `Location` in
centimetres and the same altitude frame as before. When converting from
MAVLink, compare the bits of z in metres with the float32 the legacy
decoder would produce from those centimetres. If they differ, preserve
the original bits in one additional 12-byte entry. For example, −1.125 m
executes at −112 cm and downloads as −1.125 m. The home slot is managed
separately and always reflects the vehicle's home.

The altitude is independent of the parameter blocks. An exactly
representable altitude costs nothing. Altitude alone uses one entry.
A waypoint with all four precise parameters and an inexact altitude uses
three entries (36 bytes) plus the shared trailer. The extra field does
not activate any parameter overrides. A missing or invalid altitude
entry falls back to centimetres. If a script changes the stored height,
the old float is discarded when it no longer converts to that height.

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
retained for download only. The prototype accepts finite hold and
acceptance values from 0 to 65,535, finite signed pass distances up to
65,535 metres in magnitude, and finite or default yaw.

Run `mission_storage_stress.py NEW_PLANE --waypoints-only --legacy OLD_PLANE`
from Tools/autotest with MAVLink 2 enabled. Add `--previous V2_PLANE` to
exercise an earlier prototype. Repeat with `--flash-only` to use emulated flash.
The tests fill all 655 slots including home, reject overflow and verify
reversion from extended to legacy storage. The file-backed internal test
also compares the header and every non-home record against old firmware.

### LOITER_TURNS

The legacy turn count, scaled radius, direction and exit flags are written
as before. If the decoded turn count and radius match the uploaded floats
exactly, that item requires no extension. The prototype accepts finite
turn counts from 0 through 255 and signed radii up to 65,535 metres in
magnitude. Existing vehicle limits and default radius behaviour still apply.

### LOITER_TIME

The base holds whole seconds and direction. Legacy firmware reports a
radius of +1 or -1. The extension retains fractional seconds and the signed
radius as MAVLink floats whenever the legacy round trip would change them.
This includes an explicit zero radius. Accepted durations range from 0 to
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

Script command numbers remain integers. Arguments in x and y must fit
signed 16 bits. Downgrade rounds a positive timeout up to whole seconds
so it cannot become unlimited. The two floating arguments fall back to
half precision with saturation. A gimbal motion needs a complete valid
angle or rate pair. Retract and neutral can omit both. The fallback uses
an invalid pitch when truncating an angle would incorrectly select angle
mode. Integer-only flags and device IDs remain in the base record.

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

| Command | Wire field | Accepted range | Base record on downgrade |
| --- | --- | --- | --- |
| DO_GUIDED_LIMITS | p1 timeout | 0–65535 s | Whole seconds rounded up, zero remains unlimited |
| DO_SET_RESUME_REPEAT_DIST | p1 distance | 0–65535 m | Whole metres |
| NAV_ALTITUDE_WAIT | p3 wiggle interval | 0–255 s | Whole seconds rounded up, zero remains disabled |
| NAV_PAYLOAD_PLACE | p1 descent limit | 0–655.35 m | Whole centimetres, minimum one for positive values |
| DO_ENGINE_CONTROL | p3 height delay | 0–655.35 m | Whole centimetres, minimum one for positive values |
| DO_SET_ROI_WPNEXT_OFFSET | p7 yaw offset | −327.68–327.67 degrees | Signed whole centidegrees |

A downgrade can lengthen a guided timeout or a wiggle interval by less
than one second. Sub-centimetre engine delays and descent limits become
one centimetre.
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
5.5 s setting to distinguish them from the 6 s legacy fallback. Copter
ResumeRepeatPrecision checks the distance set by the command handler.

Run `Tools/autotest/mission_command_audit.py build/sitl/bin/arduplane plane.csv`
from the repository root with MAVLink 2 enabled, the pinned dialect XML
available and pymavlink installed. Select the matching model for another
vehicle with `--model quad`, `--model rover` or `--model vectored`.
Choose a free SITL instance with `--instance`. A run reports accepted
and rejected vectors, field changes and measured block sizes. Use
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

Plane SITL accepts CONDITION_GATE (4501) through staged MAVLink uploads.
Geometry 0 tests whether the aircraft has passed a plane through the gate
perpendicular to the active leg. Parameter 2 selects horizontal (0) or
three-dimensional (1) projection and occupies a type-specific bit. No
extension is needed. As with other conditions, this delays subsequent
DO commands while navigation continues. A degenerate leg or unavailable
altitude leaves the condition unsatisfied. Other vehicles and direct
item writes reject this command.

**Downgrade clears the entire gated mission on unmodified legacy firmware.**
There is no faithful legacy substitute. Plane marks only missions containing
a gate with header `0x010065AE`. Replacing the last gate through MAVLink
or clearing the mission restores `0x65AE`. Remove gates before downgrading
or retain an external copy for re-upload. An upgrade after a legacy clear
cannot recover the discarded mission.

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
with the same index. A final optional altitude entry also sets the high
bit. Its payload is the tag `ALT1` followed by the float32 bits. Its
CRC-16 is complemented so a parameter reader cannot mistake this entry
for block two on an unchanged record. The item index retains all 15 bits.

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
its base record, never a mixture: a block that does not match the blocks
beside it is not used. An unreadable trailer is not the same as an empty
table. The table is then unknown, reads report an error and every change
to it (and every item write that could change it) fails until a reload
succeeds, so entries of other items are not lost.

When a table write fails, other items keep their entries. When one is torn
(a power loss mid-entry), the damaged slot can hide other entries from the
search until the table is next rewritten. An item then reads its base
value, never a wrong one. Only the staged upload path below recovers a
complete old or new table.

The table replaces an earlier prototype layout (an 18-byte `LTR1` footer
with a whole-mission CRC-32) that never shipped. A mission saved in that
layout loads with its base values. Released firmware is unaffected because
it never reads the end of the area.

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

Supply `--previous TURNS_ONLY_PLANE` to also exercise a turns-only prototype.
Run `Tools/autotest/mission_storage_stress.py NEW_PLANE --steps 150 --legacy OLD_PLANE`
with MAVLink 2 enabled. Add a separate run with `--flash-only` for the SITL
flash emulator. The default instance is 72. The tests use temporary files,
abrupt process exits at storage barriers, immediate kills before and after
ACK, and reconstructed torn records. They check both fractional parameters
and every non-home location after reboot.

Run `Tools/autotest/mission_storage_commands.py OLD_PLANE NEW_PLANE`
with MAVLink 2 enabled for mixed precision, legacy edits, interrupted
gate installation and removal, and downgrade. Repeat with `--storage 64`
and `--storage 80` for buffered and paged SD. The internal case also
fills 655 slots with legacy-representable commands. The Plane
`MissionConditionGate` and Copter `SplineHoldPrecision` autotests
exercise the crossing and hold in flight.

### MAVLink mission replacement in SITL

Full waypoint uploads and partial lists are staged in RAM. A partial list
starts with the current records. Home remains independent. A timeout,
restart, invalid command or insufficient extension space leaves the old
mission intact. Staging and encoding can together require roughly twice
the mission size or more. Allocation failure rejects the upload. The
synchronous commit holds the mission semaphore. Latency, concurrent
writers and hardware durability still need evaluation. Direct Lua writes,
mission.dat uploads and ordinary CLEAR_ALL remain outside this transaction.
Clearing a gated mission uses the publisher to restore the legacy header.

Byte two of the version word holds the pending marker. When adding the
first gate or removing the last, the publisher changes byte three while
the pending marker remains set and flushes before clearing the marker.
Recovery derives the target header from the reconstructed records.
A zero pending marker means committed. Values 1 through 252 locate a
redo journal in 64-byte units from the start of internal mission storage.
253 is a staged SD install (below). 255 selects `mission.stg.redo`. The marker is the commit point for these
journalled updates. Recovery replays the new mission even if the sender
never saw an ACK. A missing or invalid journal leaves storage unavailable.
Legacy firmware clears a pending mission on downgrade. Recover on new
firmware first if the mission must survive.

The 16-byte journal header stores the count, extension count, storage
size, unchanged prefix and suffix lengths in bytes, and a CRC32 over the
header fields and reconstructed target. The payload contains the changed
record span and the new extension tail. The internal journal must fit
outside both generations. When necessary it omits unchanged leading and
trailing records. SD uses a full redo image. The writer flushes and checks
the journal before persisting the marker, flushes records before saving
MIS_TOTAL, then flushes the normal version before acknowledging. Replaying
the same journal is safe if recovery itself is interrupted. Leftover
journal data is ignored once the normal version is durable.

### Staged install of a large SD mission

A paged SD mission (above 64 KiB) is replaced through a second file,
`mission.stg.new`, laid out exactly like the finished mission file with a
32-byte header after the area (`AP_Mission_Stage.h` defines the fields).
Items are written to their final places as they arrive, so RAM is two
512-byte buffers whatever the size. The header is written last and the
image is used only after reading it back verifies its CRCs. Records and
table entries arrive interleaved, so each has its own running CRC32 and
the image CRC covers those, the count, the flags and the trailer.

Installing copies the verified image into `mission.stg`. Marker 253,
used only for this, is set first on the old version word, flushed, and kept
while the records and entries are copied, the mission count is saved and
verified, and the compatibility byte is changed. It is cleared last, so
older firmware rejects the mission until it is complete. The staged version
word is never copied over the marker. With no extensions the trailer is
written as zeros where there is room, so an old table cannot reappear.

Marker 255 still selects `mission.stg.redo` for small SD files, and 253 never
reads it: recovery follows exactly the transaction the marker names. At boot
a pending 253 with a valid image repeats the install, which gives the same
result however often it was interrupted. With no valid image the mission
stays unavailable and pending, and no older copy is brought back. An image
with no marker is an upload that never reached installation and is ignored.
A mission file resized while an install is pending is not installed.

The install runs on the IO thread, in steps of a few hundred bytes of file
access within a time slice of about 2 ms (`AP_MISSION_INSTALL_SLICE_US`), because
doing it in one piece on the calling thread stalls the scheduler for tens of
seconds on a large mission and resets the board. It reads and writes the mission
file directly, so the page cache is flushed first and discarded afterwards. The
mission count is saved by the main thread. The job waits until `hal.storage->sync()`
reports every write stored and the count reads back, for at most
`AP_MISSION_COUNT_PERSIST_MS` (5 s). Where the HAL cannot confirm this the
install fails and stays pending; the marker is cleared and the staged image
dropped only after confirmation. While the
job runs the mission is unavailable: reads, writes and further uploads fail. The
final MISSION_ACK is sent when the job ends, an error ACK if it fails or exceeds
two minutes, and a repeat of the last item meanwhile is ignored. A pending
install found at boot is started the same way and never delays boot. Streaming
is used only while disarmed: an upload is refused when armed, and cancelled if
the vehicle arms during it. A pre-arm check fails while an install runs. The
result is latched until its ACK has been sent and taken, so a job that outlives
the two-minute protocol timeout still ends cleanly, and `MIS_OPTIONS`
CLEAR_ON_BOOT is applied when a recovery finishes. After a failed install the
mission stays unavailable and accepts only a whole replacement upload. Marker
253 means a staged install only on SD; on internal storage it is a journal slot.

Unit tests cut every write, flush and count save of an install, failing or
tearing it, then recover as a reboot would. At each point a version word
that unmodified firmware would accept holds the complete old or complete
new mission with its count.

A full MISSION_COUNT upload to a paged SD file streams through this path,
and so does a partial update: the unchanged items before, between and after
the changed range are copied from `mission.stg` with their entries as the new
items arrive, so RAM is the same however large the mission is. A partial
update still writes the whole image, so its cost grows with the mission;
a delta journal for small edits waits for measurements. Small SD files and
internal storage keep the RAM image and redo file. While
a stream is open, item writes, clear and truncate are refused so an
acknowledged edit cannot be overwritten by the install (home, which the
image does not hold, is still written). Reads are not served during the
install (see above). The staged file stays at the final size of the area.
At a staged install the only `hal.storage` barrier is the confirmed `MIS_TOTAL`
save, after which a reboot completes the replacement. In SITL a partial edit of
one item in a 4000-item mission is requested and acknowledged within 50 ms at
the first, middle and last index; the cost on hardware has not been measured.

**When internal storage cannot hold a journal, recovery may require a
re-upload.** Marker 254 and a zero count are persisted before overwriting
any records. A restart with this marker clears the count before restoring
the normal version. This preserves legacy capacity and prevents a mixed
mission from being used. Strict old-or-new recovery for arbitrary full
missions requires additional durable space or rejecting the replacement.

These guarantees assume ordered successful syncs, an intact storage
mapping and a single-byte marker write. SITL tests do not establish
physical flash erase behavior, filesystem directory durability, controller
write ordering or safe main-loop timing. Hardware builds retain the
existing upload path.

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
legacy mission. The prototype currently uses the 15-byte layout.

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
