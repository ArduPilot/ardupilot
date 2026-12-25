#!/usr/bin/env python3

# AP_FLAKE8_CLEAN
"""Run the production STM32H743 ECC primitive with a host register model."""

import subprocess
import tempfile
import unittest

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
COMMON = ROOT / "libraries" / "AP_HAL_ChibiOS" / "hwdef" / "common"
MODEL = ROOT / "libraries" / "AP_HAL_ChibiOS" / "tests" / "flash_ecc"


class FlashECCRegisterModelTest(unittest.TestCase):
    def test_flash_geometries(self):
        for defines in [[], ["-DBOARD_FLASH_SIZE=1024"]]:
            with self.subTest(defines=defines), tempfile.TemporaryDirectory() as directory:
                binary = Path(directory) / "test_flash_ecc"
                source = (COMMON / "flash.c").read_text()
                start = source.index("#define ECC_FLASH_BASE ")
                end = source.index("\n#endif // STM32_FLASH_STORAGE_ECC_ENABLED", start)
                extracted = Path(directory) / "flash_ecc.c"
                extracted.write_text(
                    '#include "flash.h"\n' + source[start:end] +
                    "\nbool test_storage_contains(uint32_t addr, uint32_t count) "
                    "{ return stm32_flash_storage_contains(addr, count); }\n"
                )
                subprocess.run(
                    [
                        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        *defines, f"-I{MODEL}", f"-I{COMMON}",
                        str(extracted), str(MODEL / "test_flash_ecc.c"),
                        "-o", str(binary),
                    ],
                    check=True,
                )
                subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
