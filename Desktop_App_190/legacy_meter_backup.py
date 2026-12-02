"""Save a partial, rounded legacy meter report without claiming an EEPROM backup."""

from datetime import datetime, timezone
import json
import os

import eeprom_backup


def save(path, meter_id, report):
    backup = {
        "format": "rfpm-legacy-meter-report",
        "version": 1,
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "meter_id": meter_id,
        "firmware": "user-confirmed-pre-3.0",
        "calibration_rows": report["calibration_rows"],
        "decoder_report": report["decoder_report"],
        "limitations": [
            "Live calibration table and decoder report, not an EEPROM image; calibration numbers are rounded.",
            "Decoder patterns are for the current band only; its identity is not included.",
            "Other band patterns, calibration factors and other settings are missing.",
            "Device identity and firmware version were not authenticated.",
        ],
    }
    backup["sha256"] = eeprom_backup.digest(backup)
    with open(path, "x", encoding="utf-8", newline="\n") as stream:
        json.dump(backup, stream, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    with open(path, encoding="utf-8") as stream:
        saved = json.load(stream)
    if saved != backup:
        raise ValueError("Saved legacy report verification mismatch")
