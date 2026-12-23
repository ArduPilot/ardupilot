# STM32H7 ECC protected-read test

Run `venv/bin/python -m pytest -q Tools/renode/tests/test_flash_ecc.py`.
The test needs `arm-none-eabi-gcc` on PATH and uses `build/renode/renode` if
available, otherwise `renode` on PATH. Set `RENODE` to use another executable.
It extracts the protected-read implementation from `flash.c` and compiles it
for Cortex-M7 using H723, H743 and H7A3 device headers. Renode executes it
from RAM with scripted flash and register peripherals; no flight-controller
firmware or media is modified.

The script injects status and failing-address register values when a selected
native flashword is read. It checks clean reads, single- and double-error
responses at page boundaries, bank transitions, adjacent words, the final scan
chunk, invalid ranges, and interrupt-mask restoration. A negative-control run
verifies that suppressing injection causes the test to detect the error. The
page and ECC word sizes follow the H723/H743 mapping (128 KiB/32 bytes)
and H7A3 mapping (8 KiB/16 bytes). On H7A3, it also checks consecutive
correctable and uncorrectable errors within one cache line.

The firmware enables this path for H7 boards with internal flash storage,
excluding bootloaders. H730, H750 and H755 have no such configured application
target in this repository; a future target needs its geometry and fault
handling validated even though the generic H7 guard would include it.
The H723 BotBloxDroneNet target runs AP_Periph without MAVLink. It can detect
an ECC failure, but cannot receive the MAVLink storage-recovery command.

The C++ recovery tests require the H7 flash-storage format:

```sh
./waf configure --board sitl --define AP_FLASHSTORAGE_TYPE=3 --define AP_FLASHSTORAGE_H743_ECC_TEST=1
./waf --targets tests/test_flash_storage,tests/test_storage_failure
build/sitl/tests/test_flash_storage
build/sitl/tests/test_storage_failure
```

The test define retains its historical H743 name. The recovery tests do not
all pass with SITL's default F4-style flash-storage format.

This is a fault-*status* model, not an ECC implementation. It does not generate
bus faults, model cache effects, implement flash programming or erase, run a
flight-controller board, or test recovery from a filesystem backup. In
particular, it does not establish that BFHFNMIGN suppresses an actual silicon
fault. Those cases require further models and physical validation.
