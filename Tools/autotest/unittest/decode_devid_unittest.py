#!/usr/bin/env python3

'''
Unit tests for Tools/scripts/decode_devid.py.

AP_FLAKE8_CLEAN
'''

import contextlib
import io
import json
import unittest

import decode_devid


class TestDecodeDevidCLI(unittest.TestCase):
    def test_single_id_text_output(self) -> None:
        stdout = io.StringIO()
        stderr = io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            decode_devid.main(["-C", "0x90103"])
        self.assertEqual(stderr.getvalue(), "")
        self.assertEqual(
            stdout.getvalue().strip(),
            "bus_type:DRONECAN(3)  bus:0 address:1(0x1) sensor_id:8(0x8)",
        )

    def test_multiple_ids_text_output(self) -> None:
        stdout = io.StringIO()
        stderr = io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            decode_devid.main(["-C", "590083", "0x90103"])
        self.assertIn("interpreted as decimal", stderr.getvalue())
        lines = stdout.getvalue().strip().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertTrue(lines[0].startswith("590083: bus_type:DRONECAN(3)"))
        self.assertTrue(lines[1].startswith("0x90103: bus_type:DRONECAN(3)"))

    def test_single_id_json_output(self) -> None:
        stdout = io.StringIO()
        stderr = io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            decode_devid.main(["-C", "--output-format", "json", "0x90103"])
        self.assertEqual(stderr.getvalue(), "")
        data = json.loads(stdout.getvalue())
        self.assertEqual(data["input"], "0x90103")
        self.assertEqual(data["device_id"], 590083)
        self.assertEqual(data["bus_type_name"], "DRONECAN")
        self.assertTrue(data["is_dronecan"])
        self.assertEqual(data["dronecan_sensor_id"], 8)

    def test_multiple_ids_json_output(self) -> None:
        stdout = io.StringIO()
        stderr = io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            decode_devid.main(["--output-format", "json", "590083", "0x90103"])
        data = json.loads(stdout.getvalue())
        self.assertIsInstance(data, list)
        self.assertEqual(len(data), 2)
        self.assertEqual(data[0]["input"], "590083")
        self.assertEqual(data[1]["input"], "0x90103")

    def test_invalid_id_in_batch_exits_nonzero(self) -> None:
        stdout = io.StringIO()
        stderr = io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            with self.assertRaises(SystemExit) as cm:
                decode_devid.main(["0x90103", "not_a_number"])
        self.assertEqual(cm.exception.code, 1)
        self.assertIn("0x90103: bus_type:DRONECAN(3)", stdout.getvalue())
        self.assertIn("Invalid device ID", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
