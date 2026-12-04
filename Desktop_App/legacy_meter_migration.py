"""Offline review of a partial legacy report against a meter EEPROM backup."""

import argparse
import hmac
import math
import re
import struct
import sys

import eeprom_backup
import eeprom_restore
import meter_backup


def validate_legacy(report):
    fields = {"format", "version", "captured_at", "meter_id", "firmware",
              "calibration_rows", "decoder_report", "limitations", "sha256"}
    if not isinstance(report, dict) or set(report) != fields:
        raise ValueError("Invalid legacy report fields")
    if (report["format"] != "rfpm-legacy-meter-report" or type(report["version"]) is not int
            or report["version"] != 1 or report["firmware"] != "user-confirmed-pre-3.0"):
        raise ValueError("Unsupported legacy report")
    checksum = report["sha256"]
    if not isinstance(checksum, str) or not re.fullmatch(r"[0-9a-f]{64}", checksum):
        raise ValueError("Invalid legacy report checksum")
    if not hmac.compare_digest(checksum, eeprom_backup.digest(
            {key: value for key, value in report.items() if key != "sha256"})):
        raise ValueError("Legacy report checksum mismatch")
    meter_id = report["meter_id"]
    if not isinstance(meter_id, str) or not re.fullmatch(r"[0-9]{1,3}", meter_id) or int(meter_id) > 255:
        raise ValueError("Invalid legacy meter ID")
    if not isinstance(report["captured_at"], str) or not isinstance(report["limitations"], list):
        raise ValueError("Invalid legacy report metadata")
    rows = report["calibration_rows"]
    if not isinstance(rows, list) or len(rows) != 21:
        raise ValueError("Legacy report must contain 21 calibration rows")
    for row in rows:
        if (not isinstance(row, list) or len(row) != 7 or
                not all(isinstance(value, str) for value in row) or not row[0]):
            raise ValueError("Invalid legacy calibration row")
        for value in row[1:]:
            try:
                number = float(value)
                packed = struct.pack("<f", number)
            except (ValueError, OverflowError, struct.error) as error:
                raise ValueError("Invalid legacy calibration value") from error
            if not math.isfinite(number) or not math.isfinite(struct.unpack("<f", packed)[0]):
                raise ValueError("Non-finite legacy calibration value")
    decoder = report["decoder_report"]
    if (not isinstance(decoder, list) or len(decoder) != 15 or
            any(not isinstance(value, str) or not re.fullmatch(r"[0-9]{1,3}", value) or int(value) > 255
                for value in decoder)):
        raise ValueError("Invalid legacy decoder report")
    return report


def compare(legacy_path, backup_path):
    legacy = eeprom_backup.read_backup(legacy_path, validate_legacy)
    backup = meter_backup.read_backup(backup_path)
    snapshot = meter_backup.validate_backup(backup)
    version = re.match(r"^([0-9]+)\.([0-9]+)\.[0-9]+(?:[-+].*)?$", snapshot["firmware"])
    if version is None or (int(version[1]), int(version[2])) < (3, 0):
        raise ValueError("A v3 or newer meter backup is required")
    image = bytes.fromhex(snapshot["eeprom_hex"])
    eeprom_restore.validate_candidate_image("meter", image)
    if int(legacy["meter_id"]) != image[14]:
        raise ValueError("Legacy meter ID does not match the backup")

    labels = [field[0] for field in meter_backup.BAND_FIELDS[1:7]]
    lines = [
        "OFFLINE REVIEW ONLY - no restore image is created and no device is contacted.",
        "Matching meter IDs do not prove these records belong to the same physical meter.",
        f"Legacy capture: {legacy['captured_at']}; meter ID: {legacy['meter_id']}",
        f"Backup: {backup['captured_at']}; firmware: {snapshot['firmware']}; "
        f"hardware ID: {snapshot['hardware_id']}",
        "Verify the target independently. Checksums and hardware IDs are not authenticated.",
        "Legacy values are rounded; omitted settings and all band patterns remain unknown.",
        "The decoder report's band is unidentified; its values are not mapped to the backup.",
        "",
    ]
    for index, row in enumerate(legacy["calibration_rows"]):
        base = 64 + index * 40
        try:
            name = image[base:base + 12].split(b"\0", 1)[0].decode("ascii")
        except UnicodeDecodeError as error:
            raise ValueError(f"Backup band {index} has a non-ASCII name") from error
        if row[0] != name:
            raise ValueError(f"Band {index} mismatch: legacy {row[0]!r}, backup {name!r}")
        lines.append(f"Band {index}: {name}")
        for field, label in enumerate(labels):
            current = struct.unpack_from("<f", image, base + 12 + field * 4)[0]
            lines.append(f"  {label}: backup {current:.9g}; legacy {row[field + 1]}")
        lines.append("")
    lines.append("Legacy decoder report (band unidentified): " + ", ".join(legacy["decoder_report"]))
    lines.append("No restore was performed or authorized. Recheck a fresh backup and safety before any future restore.")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Review legacy meter settings against a v3 backup offline.")
    parser.add_argument("legacy_report")
    parser.add_argument("meter_backup")
    args = parser.parse_args(argv)
    try:
        print(compare(args.legacy_report, args.meter_backup))
    except (OSError, ValueError) as error:
        print(f"Review failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
