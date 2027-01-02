#!/usr/bin/env python3

'''
Unit tests for decode_watchdog.py.

AP_FLAKE8_CLEAN
'''

import contextlib
import io
import unittest

import decode_watchdog


class TestDecodeWatchDog(unittest.TestCase):
    def _decode(self, text):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            decode_watchdog.DecodeWatchDog().run(text)
        return buf.getvalue()

    def test_statustext_decimal_ficsr_and_ie(self):
        # Format emitted by AP_Vehicle::send_watchdog_reset_statustext():
        # FA and FLR are %x; FICSR and IE are %u; TN is prefixed with ':'.
        out = self._decode(
            "APM: WDG: T-3 SL0 FL122 FT3 FA1a2b FTP177 FLR80CBB35 "
            "FICSR4196355 MM0 MC0 IE67108864 IEC12353 TN:rcin"
        )
        self.assertIn("FA             Fault Address:       0x1a2b:", out)
        self.assertIn("FLR Fault Long Return Address:    0x80CBB35:", out)
        self.assertIn("FICSR        Fault ICS Register:     0x400803: [Below]", out)
        self.assertIn("VECTACTIVE:   3  (Hard fault)", out)
        self.assertIn("IE       Internal Error Mask:    0x4000000:", out)
        self.assertNotIn("IEH", out)
        self.assertIn("TN               Thread name:         rcin:", out)
        self.assertNotIn(":rcin", out)

    def test_statustext_tn_without_colon(self):
        out = self._decode(
            "WDG: T-1 SL0 FL0 FT0 FA0 FTP0 FLR0 FICSR0 MM0 MC0 IE0 IEC0 TNmain"
        )
        self.assertIn("FICSR        Fault ICS Register:          0x0: [Below]", out)
        self.assertIn("IE       Internal Error Mask:          0x0:", out)
        self.assertIn("TN               Thread name:         main:", out)

    def test_dataflash_dict_icsr_and_hex_fields(self):
        out = self._decode(
            "WDOG {TimeUS : 949568, Tsk : -2, IE : 67108864, IEC : 1, IEL : 42, "
            "MvMsg : 0, MvCmd : 0, SmLn : 0, FL : 100, FT : 3, FA : 404947019, "
            "FP : 183, ICSR : 4196355, LR : 135203219, TN : SPI1}"
        )
        self.assertIn("FA             Fault Address:   0x1823004b:", out)
        self.assertIn("FLR Fault Long Return Address:    0x80f0993:", out)
        self.assertIn("FICSR        Fault ICS Register:     0x400803: [Below]", out)
        self.assertIn("VECTACTIVE:   3  (Hard fault)", out)

    def test_csv_log_icsr_and_hex_fields(self):
        out = self._decode(
            "WDOG, 2641424, -3, 0, 0, 0, 0, 0, 0, 122, 3, 404947019, "
            "181, 4196355, 135203219, SPI1"
        )
        self.assertIn("FA             Fault Address:   0x1823004b:", out)
        self.assertIn("FLR Fault Long Return Address:    0x80f0993:", out)
        self.assertIn("FICSR        Fault ICS Register:     0x400803: [Below]", out)
        self.assertIn("VECTACTIVE:   3  (Hard fault)", out)
        self.assertIn("ISRPENDING:   1  (Interrupt pending)", out)


if __name__ == '__main__':
    unittest.main()
