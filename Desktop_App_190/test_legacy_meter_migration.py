import contextlib
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

import eeprom_backup
import eeprom_backup_gui
import legacy_meter_backup
import legacy_meter_migration
import meter_backup
from test_meter_backup import valid_meter_image


class LegacyMeterMigrationTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.legacy_path = Path(self.folder.name) / "legacy.json"
        self.backup_path = Path(self.folder.name) / "backup.json"
        image = valid_meter_image()
        self.rows = []
        for index in range(21):
            name = f"Band{index}"
            struct.pack_into("<12s", image, 64 + index * 40, name.encode("ascii"))
            self.rows.append([name, "72.1", "-0.02000", "0.50000",
                              "73.2", "-0.03000", "0.60000"])
        snapshot = {"device": "meter", "layout": "meter-v1",
                    "firmware": "3.1.0-recovery-dev1", "hardware_id": "04e9e5010203",
                    "eeprom_offset": 0, "eeprom_hex": image.hex()}
        meter_backup.write_backup(self.backup_path, snapshot)
        legacy_meter_backup.save(self.legacy_path, "101", {
            "calibration_rows": self.rows, "decoder_report": ["0"] * 15})

    def rewrite_legacy(self, edit, checksum=True):
        data = json.loads(self.legacy_path.read_text(encoding="utf-8"))
        edit(data)
        if checksum:
            data.pop("sha256")
            data["sha256"] = eeprom_backup.digest(data)
        self.legacy_path.write_text(json.dumps(data), encoding="utf-8")

    def test_compare_displays_every_band_and_value_without_changing_files(self):
        before = (self.legacy_path.read_bytes(), self.backup_path.read_bytes())
        text = legacy_meter_migration.compare(self.legacy_path, self.backup_path)
        self.assertIn("OFFLINE REVIEW ONLY", text)
        self.assertIn("Band 0: Band0", text)
        self.assertIn("Band 20: Band20", text)
        self.assertEqual(text.count("; legacy "), 21 * 6)
        self.assertIn("legacy 72.1", text)
        self.assertIn("band unidentified", text)
        self.assertEqual(before, (self.legacy_path.read_bytes(), self.backup_path.read_bytes()))

    def test_rejects_mismatched_names_ids_and_corrupt_or_invalid_reports(self):
        cases = (
            (lambda data: data["calibration_rows"][0].__setitem__(0, "Other"), True, "Band 0 mismatch"),
            (lambda data: data.__setitem__("meter_id", "102"), True, "meter ID"),
            (lambda data: data.__setitem__("meter_id", "102"), False, "checksum mismatch"),
            (lambda data: data["calibration_rows"][0].__setitem__(1, "nan"), True, "Non-finite"),
            (lambda data: data.__setitem__("decoder_report", ["0"]), True, "decoder"),
        )
        original = self.legacy_path.read_text(encoding="utf-8")
        for edit, checksum, expected in cases:
            with self.subTest(expected=expected):
                self.legacy_path.write_text(original, encoding="utf-8")
                self.rewrite_legacy(edit, checksum)
                with self.assertRaisesRegex(ValueError, expected):
                    legacy_meter_migration.compare(self.legacy_path, self.backup_path)

    def test_cli_fails_explicitly_for_invalid_files(self):
        self.rewrite_legacy(lambda data: data.__setitem__("meter_id", "102"))
        errors = io.StringIO()
        with contextlib.redirect_stderr(errors):
            result = legacy_meter_migration.main([str(self.legacy_path), str(self.backup_path)])
        self.assertEqual(result, 1)
        self.assertIn("meter ID", errors.getvalue())

    def test_rejects_bad_backup_and_older_firmware(self):
        data = json.loads(self.backup_path.read_text(encoding="utf-8"))
        data["snapshot"]["firmware"] = "2.8.2"
        data.pop("sha256")
        data["sha256"] = eeprom_backup.digest(data)
        self.backup_path.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "v3 or newer"):
            legacy_meter_migration.compare(self.legacy_path, self.backup_path)
        data["snapshot"]["firmware"] = "3.1.0"
        self.backup_path.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            legacy_meter_migration.compare(self.legacy_path, self.backup_path)

    def test_gui_displays_offline_review_and_reports_errors(self):
        parent = mock.Mock()
        window = mock.Mock()
        text = mock.Mock()
        with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename",
                                side_effect=[str(self.legacy_path), str(self.backup_path)]),
              mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=window),
              mock.patch.object(eeprom_backup_gui.tk, "Scrollbar"),
              mock.patch.object(eeprom_backup_gui.tk, "Text", return_value=text),
              mock.patch.object(eeprom_backup_gui.window_position, "track_auxiliary_window")):
            eeprom_backup_gui.review_legacy_meter(parent)
        self.assertIn("OFFLINE REVIEW ONLY", text.insert.call_args.args[1])
        text.config.assert_called_with(state=eeprom_backup_gui.tk.DISABLED)

        with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename",
                                side_effect=["missing", str(self.backup_path)]),
              mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as showerror):
            eeprom_backup_gui.review_legacy_meter(parent)
        showerror.assert_called_once()


if __name__ == "__main__":
    unittest.main()
