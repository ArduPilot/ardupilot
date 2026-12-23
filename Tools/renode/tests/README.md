# Renode flight tests

CI runs a single physics flight, the CubeOrangePlus QuadPlane mission, with
the IMU, compass and barometer set fitted to a real CubeOrangePlus. Run it
from the repository root:

```sh
Tools/renode/tests/fetch_renode.sh
Tools/renode/tests/test_physics_flight.py quadplane --renode build/renode/renode
```

CI also runs the complete Python test directory:

```sh
python3 -m pytest -q Tools/renode/tests
```

The reset and flash-model tests use `build/renode/renode`, or the executable
specified by `RENODE`, and skip when neither is available.

The `plane` and `copter` scenarios and the CubeOrange SITL-on-hardware mission
are not run by CI but remain available for local use:

```sh
Tools/renode/tests/test_physics_flight.py plane --renode build/renode/renode
Tools/renode/tests/test_physics_flight.py copter --renode build/renode/renode
Tools/renode/tests/test_mission.py
```

`test_rc_input.py` checks emulated SBUS R/C input and R/C failsafe through the
synthetic IOMCU, the real IOMCU and a flight-controller UART. It uses
CubeOrangePlus and MatekH743 ArduPlane builds, by default from `build/`:

```sh
Tools/renode/tests/test_rc_input.py --renode build/renode/renode
```

`test_serial_passthru.py` checks bidirectional forwarding and MAVLink receive
recovery with ChibiOS UART ownership checks. Build MatekH743 Copter first:

```sh
./waf configure --board MatekH743
./waf copter
Tools/renode/tests/test_serial_passthru.py --renode build/renode/renode
```

`test_sdcard_fault.py` runs CubeOrangePlus QuadPlane with a failing microSD
card. The card either never returns data (`read`), never takes data
(`write`), answers no command (`unresponsive`), works only at a slower
clock (`slowdown`) or only 1400 ms after it is first used (`slow-start`).

- `boot-read`, `boot-write`, `boot-unresponsive`: the card fails from
  power-up. The vehicle must finish booting at most 15 s later than with a
  working card, and keep running without a reboot or a main loop stall over
  10 s. Its warnings and sensor health are compared
  with a boot with a working card, run first; anything new fails the
  scenario, apart from what needs the card (logging, scripts, terrain).
- `boot-slowdown`: the card works only at the clock set by `BRD_SD_SLOWDOWN`.
  As for the other boot scenarios, and the card must be mounted early enough
  in boot for its message interval files to be used.
- `boot-slow-start`: the card answers only 1400 ms after the first command,
  when the storage backup has stopped trying to mount it. As for
  `boot-slowdown`, with default parameters.
- `crashdump-working-card`, `crashdump-failing-card`: the firmware crashes and
  reboots. The crash dump on the card must refuse arming until it is
  acknowledged with `ARMING_CRSDP_IGN`, also while the card has stopped
  answering; after that it must only be a warning. The acknowledgement must
  survive the card failing and coming back, and the dump must then be readable.
- `crashdump-dead-card`: the card stops answering just before the crash. The
  vehicle must still reboot, report the crash (`WDG:`) and refuse arming.
- `ground-write`: the card stops taking data while the vehicle logs on the
  ground (`LOG_DISARMED`). Log list requests must not stall the main loop for
  more than 10 s, report a deadlock or an internal error, or cause a reboot.
- `flight-read`, `flight-write`, `flight-unresponsive`: the card fails at
  10 m during a 40 m VTOL hop. The vehicle must land without its main loop
  stalling for more than 1 s, and must not reboot or report a deadlock or
  internal error. Once disarmed it must answer a log list request and keep
  running; the main loop may then remount the card itself, which can take a
  few seconds, so up to 10 s is allowed.

The test builds the physics sidecar and the same QuadPlane firmware as
`test_physics_flight.py quadplane`; pass `--skip-build` to reuse them:

```sh
Tools/renode/tests/test_sdcard_fault.py --renode build/renode/renode
Tools/renode/tests/test_sdcard_fault.py flight-write --skip-build
```

`test_bdshot.py` checks bidirectional DShot telemetry with the built-in
AM32-style ESCs: all four answering, only one answering, one that is silent
and then starts answering, and extended telemetry (EDT). Build
MatekH743-bdshot Copter first:

```sh
./waf configure --board MatekH743-bdshot
./waf copter
Tools/renode/tests/test_bdshot.py --renode build/renode/renode
```

`test_dshot_esc_model.py` checks the built-in ESC model's AM32 behaviours
directly (arming, commands, EDT, 3D, signal loss); it compiles the model
with `mcs` and runs it under `mono`, and is skipped without them.

`--scripted` uses the UDP ESCs from `dshot_esc.py` instead, which covers
the UDP bridge path but has no EDT. `--am32-sitl ELF` runs the scenarios
against AM32 SITL ESCs over UDP,
with a motor test spinning motor 1. Build the ESC with `make AM32_SITL_CAN`
in an am32-firmware checkout and pass its `obj/AM32_AM32_SITL_CAN_*.elf`.

The fetch helper downloads the latest package for the host architecture from
`https://firmware.ardupilot.org/Tools/Renode/`. It verifies the package size
and SHA-256 against `latest.json` before extracting it. Set
`RENODE_PACKAGE_BASE_URL` to use another package mirror, or set
`RENODE_SOURCE_REVISION` to require a specific 40-character source revision.
`RENODE_PACKAGE_SHA256` additionally requires the package checksum to match a
trusted value. CI sets neither, so it tests the published package that
`launch.py` users get, and logs its source revision.

`run.py` downloads the SVD matching the exact MCU in the compiled `hwdef.dat`
from `https://firmware.ardupilot.org/Tools/Renode/data/SVD/`, verifies its size
and SHA-256, and caches it under `~/.cache/ardupilot/renode/data/SVD/`. Use
`RENODE_DATA_CACHE` to choose another cache or `RENODE_DATA_BASE_URL` to use a
mirror.

The mission test builds Copter with `Tools/scripts/sitl-on-hardware/sitl-on-hw.py`,
uploads and flies a four-waypoint mission, lands, downloads the DataFlash log
over MAVLink, and validates the recorded flight. Test state, Renode output, and
the downloaded `flight.BIN` are retained under `build/renode-test/`. The physics
flights build the vehicle firmware and the `renode-physics` sidecar, fly a
mission against it, and check that the detected sensor IDs match the real
hardware before arming.

During development, reuse an existing firmware build with `--skip-build`, or
pass APJ, BIN, HEX, or ELF firmware with `--firmware`. Supplying firmware skips
the board firmware build but still builds the physics sidecar unless
`--skip-build` is also used.

To boot a scenario and attach a ground station yourself, use `--interactive`:

```sh
Tools/renode/tests/test_physics_flight.py quadplane --interactive --skip-build
```

The command prints the MAVLink TCP endpoint, runs at real-time pace, and keeps
Renode and the physics sidecar alive until Ctrl-C. Add `--usb` to export the
emulated flight-controller USB device over USB/IP and automatically attach it
to the Linux VHCI controller. Perform the one-time host setup first with
`sudo Tools/renode/usbip_attach.py --install-rules`; attachment status is saved
in `usbip.log` in the test artifact directory. Add `--gdb` to open an xterm
running GDB; execution is halted at reset until `continue` is entered. GDB
requires ELF firmware because APJ, BIN, and HEX images do not contain the ELF
symbols needed by the debugger. When the harness builds firmware, `--gdb`
automatically adds `-g` to the waf configure command. With `--skip-build`, the
selected ELF must already contain debug symbols.
