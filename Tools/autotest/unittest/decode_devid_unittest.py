#!/usr/bin/env python3
"""
Unit tests for Tools/scripts/decode_devid.py

AP_FLAKE8_CLEAN
"""

import contextlib
import io
import json
import os
import sys
import unittest

from unittest import mock

TOOLS_SCRIPTS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "scripts")
)
sys.path.insert(0, TOOLS_SCRIPTS_DIR)

import decode_devid  # noqa: E402


class DecodeDevidTest(unittest.TestCase):
    def _run_main(self, argv):
        stdout = io.StringIO()
        stderr = io.StringIO()
        exit_code = 0
        with mock.patch.object(sys, "argv", ["decode_devid.py"] + argv):
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                try:
                    decode_devid.main()
                except SystemExit as ex:
                    exit_code = ex.code if isinstance(ex.code, int) else 1
        return exit_code, stdout.getvalue(), stderr.getvalue()

    def test_single_id_text_backwards_compatible(self):
        code, out, _ = self._run_main(["-C", "0x04040a"])
        self.assertEqual(code, 0)
        self.assertEqual(
            out.strip(),
            "bus_type:SPI(2)  bus:1 address:4(0x4) devtype:4(0x4) DEVTYPE_AK8963",
        )

    def test_multiple_ids_text(self):
        code, out, _ = self._run_main(["-C", "0x04040a", "0x000000"])
        self.assertEqual(code, 0)
        lines = out.strip().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertTrue(lines[0].startswith("0x04040a: bus_type:SPI(2)"))
        self.assertTrue(lines[1].startswith("0x000000: bus_type:UNKNOWN(0)"))

    def test_single_id_json(self):
        code, out, _ = self._run_main(["-C", "--output-format", "json", "0x04040a"])
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertIsInstance(data, dict)
        self.assertEqual(data["input"], "0x04040a")
        self.assertEqual(data["device_id"], 0x04040A)
        self.assertEqual(data["bus_type_name"], "SPI")
        self.assertEqual(data["device_type_name"], "DEVTYPE_AK8963")

    def test_multiple_ids_json(self):
        code, out, _ = self._run_main(["-C", "--output-format", "json", "0x04040a", "0x000000"])
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertIsInstance(data, list)
        self.assertEqual(len(data), 2)
        self.assertEqual(data[0]["input"], "0x04040a")
        self.assertEqual(data[1]["input"], "0x000000")

    def test_invalid_id_among_multiple_exits_nonzero(self):
        code, out, err = self._run_main(["-C", "0x04040a", "not_a_number"])
        self.assertNotEqual(code, 0)
        self.assertIn("0x04040a:", out)
        self.assertIn("Invalid device ID", err)


if __name__ == "__main__":
    unittest.main()
