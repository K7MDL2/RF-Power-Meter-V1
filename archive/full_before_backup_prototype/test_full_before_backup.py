import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import eeprom_backup
import meter_backup
import rotator_backup


TRANSACTION_ID = "01020304" + "00" * 12


def full_snapshot(device):
    image = bytearray((index * 17 + 3) & 255 for index in range(4284))
    image[0] = ord("G")
    return {
        "device": device,
        "layout": f"{device}-v1",
        "firmware": "3.1.0-recovery-dev1",
        "hardware_id": "04e9e5010203",
        "eeprom_offset": 0,
        "eeprom_hex": image.hex(),
    }


class FullBeforeBackupTests(unittest.TestCase):
    def test_round_trip_and_exact_transaction_match_for_both_devices(self):
        for device in ("meter", "rotator"):
            with self.subTest(device=device), tempfile.TemporaryDirectory() as folder:
                snapshot = full_snapshot(device)
                path = Path(folder) / "before.json"
                eeprom_backup.write_full_before_backup(path, snapshot, TRANSACTION_ID)
                contents = path.read_text(encoding="utf-8")
                backup = eeprom_backup.read_full_before_backup(path)
                self.assertEqual(eeprom_backup.verify_full_before_backup(
                    backup, snapshot, TRANSACTION_ID), snapshot)
                self.assertEqual(len(bytes.fromhex(backup["snapshot"]["eeprom_hex"])), 4284)
                with self.assertRaises(FileExistsError):
                    eeprom_backup.write_full_before_backup(path, snapshot, TRANSACTION_ID)
                self.assertEqual(path.read_text(encoding="utf-8"), contents)
                with self.assertRaises(ValueError):
                    (meter_backup if device == "meter" else rotator_backup).read_backup(path)
                partial = dict(snapshot, eeprom_hex=snapshot["eeprom_hex"][:(904 if device == "meter" else 18) * 2])
                with self.assertRaises(ValueError):
                    eeprom_backup.validate_full_before_backup(eeprom_backup.make_backup(partial))

    def test_rejects_partial_wrong_layout_and_invalid_transaction_before_file_creation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "before.json"
            for snapshot, transaction_id in (
                (dict(full_snapshot("meter"), eeprom_hex="47" + "00" * 903), TRANSACTION_ID),
                (dict(full_snapshot("rotator"), layout="meter-v1"), TRANSACTION_ID),
                (dict(full_snapshot("meter"), eeprom_hex="47" + "00" * 4284), TRANSACTION_ID),
                (full_snapshot("meter"), "0" * 32),
                (full_snapshot("meter"), "ab" * 15),
                (full_snapshot("meter"), "AB" * 16),
            ):
                with self.subTest(snapshot=snapshot["device"], transaction_id=transaction_id):
                    with self.assertRaises(ValueError):
                        eeprom_backup.write_full_before_backup(path, snapshot, transaction_id)
                    self.assertFalse(path.exists())

    def test_corruption_and_snapshot_or_transaction_mismatch_fail(self):
        snapshot = full_snapshot("rotator")
        backup = eeprom_backup.make_full_before_backup(snapshot, TRANSACTION_ID)
        changed = copy.deepcopy(backup)
        changed["snapshot"]["eeprom_hex"] = "47" + "00" * 4283
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            eeprom_backup.validate_full_before_backup(changed)
        with self.assertRaisesRegex(ValueError, "transaction ID mismatch"):
            eeprom_backup.verify_full_before_backup(backup, snapshot, "02" + "00" * 15)
        rebound = copy.deepcopy(backup)
        rebound["transaction_id"] = "02" + "00" * 15
        rebound["sha256"] = eeprom_backup.digest(
            {key: value for key, value in rebound.items() if key != "sha256"})
        with self.assertRaisesRegex(ValueError, "transaction ID mismatch"):
            eeprom_backup.verify_full_before_backup(rebound, snapshot, TRANSACTION_ID)
        changed["sha256"] = eeprom_backup.digest(
            {key: value for key, value in changed.items() if key != "sha256"})
        with self.assertRaisesRegex(ValueError, "does not match"):
            eeprom_backup.verify_full_before_backup(changed, snapshot, TRANSACTION_ID)
        for field, value in (
            ("hardware_id", "04e9e5010204"),
            ("firmware", "3.1.0-other"),
            ("eeprom_hex", snapshot["eeprom_hex"][:-2] + "ff"),
        ):
            expected = dict(snapshot, **{field: value})
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "does not match"):
                eeprom_backup.verify_full_before_backup(backup, expected, TRANSACTION_ID)

    def test_readback_and_storage_failures_are_reported(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "before.json"
            snapshot = full_snapshot("meter")
            with mock.patch.object(eeprom_backup, "read_backup", side_effect=OSError("read failed")):
                with self.assertRaisesRegex(OSError, "read failed"):
                    eeprom_backup.write_full_before_backup(path, snapshot, TRANSACTION_ID)
            path.unlink()
            with mock.patch.object(eeprom_backup.os, "fsync", side_effect=OSError("sync failed")):
                with self.assertRaisesRegex(OSError, "sync failed"):
                    eeprom_backup.write_full_before_backup(path, snapshot, TRANSACTION_ID)
            path.unlink()
            other = eeprom_backup.make_full_before_backup(snapshot, "02" + "00" * 15)
            with mock.patch.object(eeprom_backup, "read_backup", return_value=other):
                with self.assertRaisesRegex(ValueError, "verification mismatch"):
                    eeprom_backup.write_full_before_backup(path, snapshot, TRANSACTION_ID)
            path.write_text(json.dumps(other) + " " * 16384, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "too large"):
                eeprom_backup.read_full_before_backup(path)


if __name__ == "__main__":
    unittest.main()
