#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Exercise H7 protected-read code on Renode's Cortex-M7."""

import os
import shutil
import subprocess

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = Path(__file__).parent / "flash_ecc"
COMMON = ROOT / "libraries/AP_HAL_ChibiOS/hwdef/common"
CHIBIOS = ROOT / "modules/ChibiOS/os/common/ext"

READ_HOOK = """
poison = sysbus.ReadDoubleWord(0x2001f000)
severity = sysbus.ReadDoubleWord(0x2001f004)
word_size = sysbus.ReadDoubleWord(0x2001f008)
address = 0x08000000 + offset
poison2 = sysbus.ReadDoubleWord(0x2001f014)
if poison2 and address // word_size == poison2 // word_size:
    poison = poison2
    severity = sysbus.ReadDoubleWord(0x2001f018)
if severity and address // word_size == poison // word_size:
    bank = 0x100 if address >= 0x08100000 else 0
    bank_base = 0x08100000 if bank else 0x08000000
    status = 0x52002010 + bank
    old_status = sysbus.ReadDoubleWord(status)
    sysbus.WriteDoubleWord(status, old_status | severity)
    if not old_status:
        sysbus.WriteDoubleWord(0x52002060 + bank, (address - bank_base) // word_size)
"""

WRITE_HOOK = """
if offset == 0x14 or offset == 0x114:
    status = 0x52002000 + offset - 4
    sysbus.WriteDoubleWord(status, sysbus.ReadDoubleWord(status) & ~value)
"""


@pytest.mark.parametrize("mcu,size,inject,expected", [
    ("STM32H743xx", 2048, True, "600D0020"),
    ("STM32H743xx", 2048, False, "BAD00002"),
    ("STM32H723xx", 1024, True, "600D001F"),
    ("STM32H7A3xx", 2048, True, "600D0029"),
])
def test_protected_read_on_cortex_m7(tmp_path, mcu, size, inject, expected):
    if not shutil.which("arm-none-eabi-gcc"):
        pytest.skip("arm-none-eabi-gcc is required")
    local_renode = ROOT / "build/renode/renode"
    renode = os.environ.get("RENODE", str(local_renode) if local_renode.is_file() else "renode")
    if not shutil.which(renode):
        if "RENODE" in os.environ:
            pytest.fail(f"RENODE executable not found: {renode}")
        pytest.skip("install Renode or set RENODE")
    elf = tmp_path / "flash_ecc.elf"
    source = (COMMON / "flash.c").read_text()
    start = source.index("#define ECC_FLASH_BASE ")
    end = source.index("\nstatic bool stm32_flash_storage_contains", start)
    extracted = tmp_path / "flash_ecc.c"
    extracted.write_text('#include "flash.h"\n' + source[start:end] + "\n")
    subprocess.run([
        "arm-none-eabi-gcc", "-mcpu=cortex-m7", "-mthumb", "-O2",
        "-ffreestanding", "-nostdlib", "-Wall", "-Wextra", "-Werror",
        f"-D{mcu}", f"-DBOARD_FLASH_SIZE={size}",
        f"-I{FIXTURE}", f"-I{COMMON}",
        f"-I{CHIBIOS / 'ST/STM32H7xx'}",
        f"-I{CHIBIOS / 'ARM/CMSIS/Core/Include'}",
        str(extracted), str(FIXTURE / "test.c"),
        f"-T{FIXTURE / 'link.ld'}", "-o", str(elf),
    ], check=True, capture_output=True, text=True)

    platform = tmp_path / "test.repl"
    platform.write_text("""
cpu: CPU.CortexM @ sysbus
    cpuType: "cortex-m7"
    nvic: nvic
nvic: IRQControllers.NVIC @ sysbus 0xe000e000
    -> cpu@0
ram: Memory.MappedMemory @ sysbus 0x20000000
    size: 0x20000
flash: Python.PythonPeripheral @ sysbus 0x08000000
    size: 0x200000
    initable: false
    script: "request.Value = 0xa5"
regs: Memory.ArrayMemory @ sysbus 0x52002000
    size: 0x200
""")
    script = tmp_path / "test.resc"
    read_hook = READ_HOOK if inject else "pass"
    script.write_text(f"""
mach create
machine LoadPlatformDescription @{platform}
sysbus LoadELF @{elf}
cpu VectorTableOffset 0x20000000
$read_hook = \"\"\"
{read_hook}
\"\"\"
$write_hook = \"\"\"
{WRITE_HOOK}
\"\"\"
sysbus SetHookAfterPeripheralRead flash $read_hook
sysbus SetHookBeforePeripheralWrite regs $write_hook
emulation RunFor "0.1"
python "print('ECC_RESULT=%08X' % monitor.Machine.SystemBus.ReadDoubleWord(0x2001f00c))"
quit
""")
    result = subprocess.run(
        [renode, "--disable-gui", "--console", "--plain", str(script)],
        check=True, capture_output=True, text=True, timeout=90,
    )
    assert f"ECC_RESULT={expected}" in result.stdout, result.stdout + result.stderr
