'''Regression tests for the 4.7 parameter conversion tool.

AP_FLAKE8_CLEAN
'''

import subprocess
import sys
import tempfile
import unittest

from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "convert_params_4_7.py"


class TestConvertParams47(unittest.TestCase):
    def test_repeated_export_skips_nested_output_directory(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            configs = root / "configs"
            source = configs / "original" / "vehicle.param"
            similarly_named = configs / "out-backup" / "backup.parm"
            source.parent.mkdir(parents=True)
            similarly_named.parent.mkdir()
            source.write_text("SYSID_THISMAV,7\n", encoding="utf-8")
            similarly_named.write_text("SYSID_THISMAV,9\n", encoding="utf-8")

            command = [sys.executable, "-B", str(SCRIPT), "--output-dir", "configs/out", "configs"]
            subprocess.run(command, cwd=root, check=True, capture_output=True)
            source.write_text("SYSID_THISMAV,8\n", encoding="utf-8")
            subprocess.run(command, cwd=root, check=True, capture_output=True)

            output = configs / "out"
            self.assertEqual(
                sorted(path.relative_to(output).as_posix() for path in output.rglob("*") if path.is_file()),
                ["original/vehicle.param", "out-backup/backup.parm"],
            )
            self.assertEqual((output / "original/vehicle.param").read_text(encoding="utf-8"), "MAV_SYSID,8\n")
            self.assertEqual((output / "out-backup/backup.parm").read_text(encoding="utf-8"), "MAV_SYSID,9\n")
            self.assertEqual(source.read_text(encoding="utf-8"), "SYSID_THISMAV,8\n")


if __name__ == "__main__":
    unittest.main()
