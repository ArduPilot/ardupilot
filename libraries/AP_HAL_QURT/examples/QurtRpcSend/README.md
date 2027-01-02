# QuRT RPC send bench test

This example checks whether two threads can enter `sl_client_send_data()`
at the same time through `qurt_rpc_send()`. An example-only linker wrapper
recognizes two test buffers by address and simulates successful sends. All
other messages, including console output, go to the real SLPI service.
The test checks for overlapping calls without trying to trigger a crash
inside the service.

## Build and run on VOXL2

Build in the usual QuRT Docker environment from the repository root.

```sh
./waf configure --board ModalAI-VOXL2
./waf --targets examples/QurtRpcSend
```

The DSP shared library can link with unresolved symbols. Check for C++
imports before loading it. With the VOXL2 SDK this should print nothing.

```sh
readelf --dyn-syms --wide build/ModalAI-VOXL2/examples/QurtRpcSend |
    awk '$7 == "UND" && $8 ~ /^_Z/ {print $8}' | c++filt
```

Use a bench target with the propellers removed and the flight stack stopped.
The example starts the normal QuRT HAL drivers. Skip `install.sh`, which
installs Copter. Stage both files from the repository root.

```sh
adb push build/ModalAI-VOXL2/examples/QurtRpcSend /tmp/QurtRpcSend.so
adb push build/ModalAI-VOXL2/ardupilot /tmp/ardupilot-rpc-test
adb shell
```

On a VOXL2 with an existing ArduPilot installation, run the following in
the target shell. The host loads the DSP image by the name `ArduPilot.so`.
Check for a stray `/ArduPilot.so` first. It can take precedence over the
copy in `/usr/lib/rfsa/adsp`. If a backup already exists, check it before
proceeding.

```sh
test ! -e /ArduPilot.so &&
    systemctl stop voxl-ardupilot &&
    cd /usr/lib/rfsa/adsp &&
    test ! -e ArduPilot.so.saved &&
    mv ArduPilot.so ArduPilot.so.saved &&
    cp /tmp/QurtRpcSend.so ArduPilot.so &&
    chmod +x /tmp/ardupilot-rpc-test &&
    /tmp/ardupilot-rpc-test
```

Capture the lines beginning with `QurtRpcSend`. Press Ctrl+C after the
summary and restore the original DSP image before restarting any services.

```sh
cd /usr/lib/rfsa/adsp && mv ArduPilot.so.saved ArduPilot.so
```

## Interpret the output

The first sender holds the wrapper open for 100 ms once the worker is
ready to send. The worker records whether it entered during that interval
and how long its call took.

- In the control, the first sender bypasses the HAL lock. Expect
  `overlap=1` both before and after the fix.
- In the HAL test, both threads call `qurt_rpc_send()`. With concurrent
  entry, expect `overlap=1` and `QurtRpcSend FAIL control=1 serialized=0`.
- With serialized sends, expect `overlap=0`, `second_us` around 100000
  and `QurtRpcSend PASS control=1 serialized=1`.

`ERROR` means the result is inconclusive. The test requires a working
control, two successful sends and a worker that reaches the wrapper.
If there is no overlap, the worker must have spent at least 90 ms in its
call to rule out a late start.

## VOXL2 baseline

Observed with the QuRT HAL at `7a25fcbab1`. Both senders reached the
wrapper concurrently. The second HAL call returned in 1 µs while the
first was held for 100 ms.

```text
QurtRpcSend hold_ms=100
QurtRpcSend control first_ok=1 second_ok=1 entered=1 overlap=1 second_us=2
QurtRpcSend HAL first_ok=1 second_ok=1 entered=1 overlap=1 second_us=1
QurtRpcSend FAIL control=1 serialized=0
```

## VOXL2 after the fix

With the mutex in `qurt_rpc_send()`, the same test still detected overlap
in the control. In the HAL test, the second sender entered the wrapper
after the first sender left. Its call took 101,237 µs. Both sends succeeded.

```text
QurtRpcSend hold_ms=100
QurtRpcSend control first_ok=1 second_ok=1 entered=1 overlap=1 second_us=2
QurtRpcSend HAL first_ok=1 second_ok=1 entered=1 overlap=0 second_us=101237
QurtRpcSend PASS control=1 serialized=1
```
