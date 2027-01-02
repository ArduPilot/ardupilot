# Remote UART host test

This Linux test runs the real `RemoteUARTDriver` against two pseudoterminals.
It uses the native C++ compiler in the QuRT build container. It requires
neither a VOXL board nor a running SLPI service.

## Build and run

From the repository root, use the host compiler and the driver's source
directory. Both the driver and the test must use the same version of
`RemoteUARTDriver.h`.

```sh
host=libraries/AP_HAL_QURT/ap_host
driver=$host/src
g++ -std=gnu++14 -Wall -Wextra -pthread -I"$driver" -I"$host/libslpi-link-api/inc" \
    "$host/tests/test_remote_uart.cpp" "$driver/RemoteUARTDriver.cpp" \
    -Wl,--wrap=open,--wrap=read -lutil -o /tmp/test_remote_uart
/tmp/test_remote_uart
```

To compare revisions, set `driver` to a copy of the earlier source directory
containing `RemoteUARTDriver.cpp`, `RemoteUARTDriver.h` and `protocol.h`, then
repeat the same build and run commands.

## What the test checks

The test redirects the driver's two device paths to pseudoterminals, preserving
the flags passed to `open()`. It verifies each port can transmit, pauses output
on the first port with `tcflow()`, then confirms a separate nonblocking write
gets `EAGAIN`.

One thread writes to the paused port and then the healthy port, as the shared
SLPI callback would. The test waits up to one second for the second byte
before resuming the first port.

- With blocking writes, the healthy port receives its byte only after the
  first port resumes. Expect `other_port_progress=0` and `RemoteUART FAIL`.
- With nonblocking writes, the first port drops the byte and the healthy port
  receives its byte while the first is paused. Expect `stalled_dropped=1`,
  `other_port_progress=1` and `RemoteUART PASS`.
- In both cases, `other_port_delivered=1` confirms that the healthy UART works.

A linker wrapper injects one `EIO` on the first port's first read. The resulting
receive error in the log is intentional. The test sends a byte back through
the terminal and checks that the receiver forwards it to a stand-in for
`slpi_link_send()` (`rx_recovered=1`). It also checks for a busy loop by
counting idle reads over 50 ms.

Exit status 0 means pass, 1 means a regression, and 2 means setup failed.
A ten-second alarm bounds the entire test, including receiver shutdown.

## Results in the QuRT build container

The same Linux pseudoterminal test ran against both versions of the driver.
With the baseline at `460f76262d`, the healthy port received its byte only
after the test resumed the stalled port.

```text
RemoteUART stalled_dropped=0 other_port_progress=0 other_port_delivered=1 rx_recovered=1 idle_reads=0
RemoteUART FAIL
```

With nonblocking writes, the stalled port returned `EAGAIN` and the driver
dropped its byte. The healthy port received its byte while the first port
was still paused. Both versions recovered from the injected read error.

```text
RemoteUART stalled_dropped=1 other_port_progress=1 other_port_delivered=1 rx_recovered=1 idle_reads=0
RemoteUART PASS
```
