#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import pathlib
import subprocess
import sys
import tempfile
import unittest

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / 'scripts' / 'convert_params_4_7.py'


class ConvertParams47Test(unittest.TestCase):
    def run_converter(self, args, cwd=None):
        return subprocess.run(
            [sys.executable, str(SCRIPT), *args],
            cwd=cwd,
            capture_output=True,
            text=True,
        )

    def test_multiple_files_same_name_in_different_dirs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            (root / 'dir_a').mkdir()
            (root / 'dir_b').mkdir()
            file_a = root / 'dir_a' / 'copter.param'
            file_b = root / 'dir_b' / 'copter.param'
            file_a.write_text('FRAME_CLASS,1\nWPNAV_SPEED,500\n', encoding='utf-8')
            file_b.write_text('FRAME_CLASS,1\nWPNAV_SPEED,800\n', encoding='utf-8')
            out_dir = root / 'out'

            result = self.run_converter(['--output-dir', str(out_dir), str(file_a), str(file_b)])
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)

            out_a = out_dir / 'dir_a' / 'copter.param'
            out_b = out_dir / 'dir_b' / 'copter.param'
            self.assertTrue(out_a.is_file())
            self.assertTrue(out_b.is_file())
            self.assertIn('WP_SPD,5', out_a.read_text(encoding='utf-8'))
            self.assertIn('WP_SPD,8', out_b.read_text(encoding='utf-8'))

    def test_multiple_directories_preserve_distinguishing_roots(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            (root / 'fleet_a' / 'sub').mkdir(parents=True)
            (root / 'fleet_b' / 'sub').mkdir(parents=True)
            (root / 'fleet_a' / 'sub' / 'craft.param').write_text(
                'FRAME_CLASS,1\nWPNAV_SPEED,400\n', encoding='utf-8'
            )
            (root / 'fleet_b' / 'sub' / 'craft.param').write_text(
                'FRAME_CLASS,1\nWPNAV_SPEED,600\n', encoding='utf-8'
            )
            out_dir = root / 'out'

            result = self.run_converter([
                '--output-dir', str(out_dir),
                str(root / 'fleet_a'),
                str(root / 'fleet_b'),
            ])
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)

            self.assertIn('WP_SPD,4', (out_dir / 'fleet_a' / 'sub' / 'craft.param').read_text(encoding='utf-8'))
            self.assertIn('WP_SPD,6', (out_dir / 'fleet_b' / 'sub' / 'craft.param').read_text(encoding='utf-8'))

    def test_multiple_files_in_same_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            in_dir = root / 'params'
            in_dir.mkdir()
            file_1 = in_dir / 'one.param'
            file_2 = in_dir / 'two.param'
            file_1.write_text('FRAME_CLASS,1\nWPNAV_SPEED,300\n', encoding='utf-8')
            file_2.write_text('FRAME_CLASS,1\nWPNAV_SPEED,700\n', encoding='utf-8')
            out_dir = root / 'out'

            result = self.run_converter(['--output-dir', str(out_dir), str(file_1), str(file_2)])
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)

            self.assertIn('WP_SPD,3', (out_dir / 'one.param').read_text(encoding='utf-8'))
            self.assertIn('WP_SPD,7', (out_dir / 'two.param').read_text(encoding='utf-8'))

    def test_overlapping_and_duplicate_inputs_are_deduplicated(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            in_dir = root / 'params'
            in_dir.mkdir()
            file_1 = in_dir / 'one.param'
            file_1.write_text('FRAME_CLASS,1\nWPNAV_SPEED,200\n', encoding='utf-8')
            out_dir = root / 'out'

            result = self.run_converter(['--output-dir', str(out_dir), str(in_dir), str(file_1), str(file_1)])
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
            self.assertIn('WP_SPD,2', (out_dir / 'one.param').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
