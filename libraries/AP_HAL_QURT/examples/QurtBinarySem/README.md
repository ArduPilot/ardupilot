# QuRT binary semaphore bench test

This example runs once at startup. It calls the current HAL binary semaphore
and uses example-only linker wrappers to report the underlying pthread return
codes. A separate native pthread timeout checks the target clock and runtime.

## Build and run on VOXL2

Build in the usual QuRT Docker environment from the repository root.

```sh
./waf configure --board ModalAI-VOXL2
./waf --targets examples/QurtBinarySem
```

The DSP image is a shared library, so the build can succeed with unresolved
symbols. Before loading it, check for C++ imports the SLPI runtime cannot
provide. With the VOXL2 SDK this command should print nothing.

```sh
readelf --dyn-syms --wide build/ModalAI-VOXL2/examples/QurtBinarySem |
    awk '$7 == "UND" && $8 ~ /^_Z/ {print $8}' | c++filt
```

Use a bench target with the propellers removed and the flight stack stopped.
The example starts the usual QuRT HAL drivers. The host loads the DSP image
by the name `ArduPilot.so`. Skip `install.sh` because it installs Copter.

From the repository root, stage both build outputs using ADB.

```sh
adb push build/ModalAI-VOXL2/examples/QurtBinarySem /tmp/QurtBinarySem.so
adb push build/ModalAI-VOXL2/ardupilot /tmp/ardupilot-sem-test
adb shell
```

On a VOXL2 with an existing ArduPilot installation, run these commands in
the target shell. Keep the backup until the test is finished. If a backup
already exists, check it before proceeding.

```sh
systemctl stop voxl-ardupilot &&
    cd /usr/lib/rfsa/adsp &&
    test ! -e ArduPilot.so.saved &&
    mv ArduPilot.so ArduPilot.so.saved &&
    cp /tmp/QurtBinarySem.so ArduPilot.so &&
    chmod +x /tmp/ardupilot-sem-test &&
    /tmp/ardupilot-sem-test
```

Capture the lines beginning with `QurtBinarySem`. Press Ctrl+C after the
summary and restore the original DSP image before restarting any services.

```sh
cd /usr/lib/rfsa/adsp && mv ArduPilot.so.saved ArduPilot.so
```

## Interpret the output

- The control uses `PTHREAD_COND_INITIALIZER` and a normal mutex. Expect
  `ETIMEDOUT` after about 100,000 µs. If `control=0`, check the native
  timeout and clock before drawing conclusions from the HAL timing.
- The HAL test starts with an unsignaled, statically allocated semaphore.
  Both a real timeout and an error return `result=0`. A zero condition
  handle, `rc=22` (`EINVAL`) and a near-immediate return from `wait()`
  reproduce the suspected failure. The timeout check allows 10 ms of
  early timing variation.
- A worker calls `wait_blocking()`. The main thread waits until the worker
  reaches `pthread_cond_wait()`, delays 50 ms and calls `signal()`.
  `returned_before_signal=1` means the worker had already returned. Check
  both pthread return codes. A working wakeup returns `result=1` with both
  codes zero.

A working implementation should print `PASS control=1 timeout=1 wakeup=1`.
The test skips the HAL waits if it detects a nonzero condition handle
paired with a recursive mutex, which can trigger a QuRT assertion.

## VOXL2 baseline

Observed with the QuRT HAL at `c48f309951ac` and the existing Hexagon SDK
toolchain. The native wait lasted the full 100 ms. Both HAL waits returned
`EINVAL` before the scheduled signal, and the signal itself failed.

```text
QurtBinarySem timeout_us=100000 signal_delay_ms=50 EINVAL=22 ETIMEDOUT=145
QurtBinarySem control timedwait rc=145 elapsed_us=100011
QurtBinarySem cond=0x00000000 mutex_type=2 RECURSIVE=2
QurtBinarySem wait result=0 rc=22 elapsed_us=6
QurtBinarySem signal rc=22 returned_before_signal=1
QurtBinarySem wait_blocking result=0 rc=22 elapsed_us=4
QurtBinarySem FAIL control=1 timeout=0 wakeup=0
```

## VOXL2 after the fix

The same test passed with the existing Hexagon SDK toolchain after initializing
the condition variable with `PTHREAD_COND_INITIALIZER` and using a normal mutex
inside the binary semaphore. The timed wait returned `ETIMEDOUT` after 100 ms.
The blocking wait returned successfully after the signal.

```text
QurtBinarySem timeout_us=100000 signal_delay_ms=50 EINVAL=22 ETIMEDOUT=145
QurtBinarySem control timedwait rc=145 elapsed_us=100028
QurtBinarySem cond=0xffffffff mutex_type=1 RECURSIVE=2
QurtBinarySem wait result=0 rc=145 elapsed_us=100025
QurtBinarySem signal rc=0 returned_before_signal=0
QurtBinarySem wait_blocking result=1 rc=0 elapsed_us=51438
QurtBinarySem PASS control=1 timeout=1 wakeup=1
```
