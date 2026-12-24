#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import pathlib
import subprocess
import sys
import unittest

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / 'scripts' / 'decode_watchdog.py'


class DecodeWatchDogTest(unittest.TestCase):
    def run_decoder(self, line):
        return subprocess.run(
            [sys.executable, str(SCRIPT), line],
            capture_output=True,
            text=True,
        )

    def test_statustext_decimal_ficsr_and_ie(self):
        line = (
            "APM: WDG: T-3 SL0 FL122 FT3 FAdeadbeef FTP177 "
            "FLR80CBB35 FICSR4196355 MM0 MC0 IE67108864 IEC12353 TN:rcin"
        )
        result = self.run_decoder(line)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn("Fault Address:   0xdeadbeef", result.stdout)
        self.assertIn("Fault ICS Register:     0x400803: [Below]", result.stdout)
        self.assertIn("VECTACTIVE:   3  (Hard fault)", result.stdout)
        self.assertIn("Internal Error Mask:    0x4000000: ?????", result.stdout)

    def test_csv_log_decimal_icsr_and_ie(self):
        line = "WDOG, 2641424, -3, 67108864, 1, 10, 0, 0, 0, 122, 3, 404947019, 181, 4196355, 135203219, SPI1"
        result = self.run_decoder(line)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn("Fault Address:   0x1823004b", result.stdout)
        self.assertIn("Fault Long Return Address:    0x80f0993", result.stdout)
        self.assertIn("Fault ICS Register:     0x400803: [Below]", result.stdout)
        self.assertIn("Internal Error Mask:    0x4000000: ?????", result.stdout)

    def test_dataflash_dump_decimal_icsr_and_ie(self):
        line = (
            "WDOG {TimeUS : 949568, Task : -2, IErr : 67108864, IEC : 1, "
            "MavMsg : 0, MvCmd : 0, SemLine : 0, FL : 100, FT : 3, "
            "FA : 404947019, FP : 183, ICSR : 4196355}"
        )
        result = self.run_decoder(line)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn("Fault Address:   0x1823004b", result.stdout)
        self.assertIn("Fault ICS Register:     0x400803: [Below]", result.stdout)
        self.assertIn("Internal Error Mask:    0x4000000: ?????", result.stdout)

    def test_unrecognized_input_fails(self):
        result = self.run_decoder("not a watchdog line")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Text not recognised", result.stderr)


if __name__ == '__main__':
    unittest.main()
