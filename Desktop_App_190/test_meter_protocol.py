import json
import tempfile
import unittest
from pathlib import Path

import eeprom_backup
import legacy_meter_backup
import meter_protocol


class MeterProtocolTests(unittest.TestCase):
    def setUp(self):
        self.monitor = meter_protocol.MeterProtocol()
        self.monitor.reset("101")

    def test_fragmented_version_and_mismatch(self):
        self.monitor.feed("102,175,9,3.0.0\r\n101,175,")
        self.assertEqual(self.monitor.status(), ("unknown", None, "", False))
        self.monitor.feed("1,3.0.0\r\n")
        self.assertEqual(self.monitor.status(), ("compatible", 1, "3.0.0", True))
        self.monitor.feed("101,175,2,4.0.0\r\n")
        self.assertEqual(self.monitor.status(), ("mismatch", 2, "4.0.0", True))
        self.monitor.feed("101,175,bad,4.0.0\r\n")
        self.assertEqual(self.monitor.status()[0], "invalid")

    def test_legacy_capture_requires_responding_unknown_version_and_complete_report(self):
        self.assertFalse(self.monitor.begin_capture())
        self.monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(self.monitor.begin_capture())
        rows = [f"101,150,Band{i},72.1,-0.02000,0.50000,73.2,-0.03000,0.60000\r\n"
                for i in range(21)]
        for row in rows[:20]:
            self.monitor.feed(row)
        self.assertIsNone(self.monitor.capture_result())
        self.monitor.feed(rows[20] + "101,172,1,2,3,4,5,6,7,8,9,1,0,1,0,1,0\r\n")
        report = self.monitor.capture_result()
        self.assertIsNotNone(report)
        if report is None:
            self.fail("Expected a complete report")
        self.assertEqual(len(report["calibration_rows"]), 21)
        self.assertEqual(report["calibration_rows"][0], [
            "Band0", "72.1", "-0.02000", "0.50000", "73.2", "-0.03000", "0.60000"])
        self.assertEqual(report["decoder_report"], [str(i) for i in (
            1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 0, 1, 0, 1, 0)])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "legacy.json"
            legacy_meter_backup.save(path, "101", report)
            saved = json.loads(path.read_text(encoding="utf-8"))
            digest = saved.pop("sha256")
            self.assertEqual(digest, eeprom_backup.digest(saved))
            self.assertEqual(saved["format"], "rfpm-legacy-meter-report")
            self.assertIn("rounded", saved["limitations"][0])
            with self.assertRaises(FileExistsError):
                legacy_meter_backup.save(path, "101", report)
        self.monitor.end_capture()

    def test_malformed_reports_and_late_version_fail_capture(self):
        for message in (
            "101,150,HF,nan,1,2,3,4,5\r\n",
            "101,172,1,2\r\n",
            "101,175,1,3.0.0\r\n",
            "101,175,bad,3.0.0\r\n",
            "x" * (meter_protocol.MAX_BUFFER + 1) + "\n",
        ):
            with self.subTest(message=message):
                self.monitor.reset("101")
                self.monitor.feed("101,170,144MHz,0\r\n")
                self.assertTrue(self.monitor.begin_capture())
                self.monitor.feed(message)
                with self.assertRaises(ValueError):
                    self.monitor.capture_result()

    def test_buffer_overflow_fails_closed(self):
        self.monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(self.monitor.begin_capture())
        self.monitor.feed("x" * (meter_protocol.MAX_BUFFER + 1))
        with self.assertRaisesRegex(ValueError, "buffer"):
            self.monitor.capture_result()

    def test_device_calibration_error_fails_capture(self):
        self.monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(self.monitor.begin_capture())
        self.monitor.feed("101,150,ERROR,12\r\n")
        with self.assertRaisesRegex(ValueError, "rejected calibration table row 12"):
            self.monitor.capture_result()


if __name__ == "__main__":
    unittest.main()
