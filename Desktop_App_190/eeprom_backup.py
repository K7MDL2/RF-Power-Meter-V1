"""Shared file format for read-only EEPROM backups."""

from datetime import datetime, timezone
import hashlib
import hmac
import json
import os
import re


MAX_BACKUP_CHARS = 16384
FULL_EEPROM_SIZE = 4284
FULL_LAYOUTS = {"meter": "meter-v1", "rotator": "rotator-v1"}


def digest(backup):
    content = json.dumps(backup, sort_keys=True, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(content.encode("ascii")).hexdigest()


def make_backup(snapshot):
    backup = {
        "format": "rfpm-eeprom-backup",
        "version": 1,
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "snapshot": snapshot,
    }
    backup["sha256"] = digest(backup)
    return backup


def validate_identity(snapshot, device, layout):
    if snapshot["device"] != device or snapshot["layout"] != layout:
        raise ValueError("Unsupported backup device or EEPROM layout")
    if not isinstance(snapshot["firmware"], str) or not re.fullmatch(r"[a-zA-Z0-9.+_-]{1,48}", snapshot["firmware"]):
        raise ValueError("Invalid backup firmware identifier")
    if not isinstance(snapshot["hardware_id"], str) or not re.fullmatch(r"[0-9a-f]{12}", snapshot["hardware_id"]):
        raise ValueError("Invalid backup hardware identifier")


def validate_snapshot(snapshot, device, layout, image_size):
    if not isinstance(snapshot, dict) or set(snapshot) != {
        "device", "layout", "firmware", "hardware_id", "eeprom_offset", "eeprom_hex"
    }:
        raise ValueError("Invalid snapshot fields")
    validate_identity(snapshot, device, layout)
    image = snapshot["eeprom_hex"]
    if type(snapshot["eeprom_offset"]) is not int or snapshot["eeprom_offset"] != 0:
        raise ValueError("Invalid EEPROM offset")
    if not isinstance(image, str) or not re.fullmatch(rf"[0-9a-f]{{{image_size * 2}}}", image) or not image.startswith("47"):
        raise ValueError("Invalid or uninitialized backup EEPROM image")
    return snapshot


def validate_backup(backup, device, layout, image_size):
    if not isinstance(backup, dict) or set(backup) != {
        "format", "version", "captured_at", "snapshot", "sha256"
    }:
        raise ValueError("Invalid backup fields")
    if backup["format"] != "rfpm-eeprom-backup" or type(backup["version"]) is not int or backup["version"] != 1:
        raise ValueError("Unsupported backup format")
    if not isinstance(backup["captured_at"], str):
        raise ValueError("Invalid backup timestamp")
    snapshot = validate_snapshot(backup["snapshot"], device, layout, image_size)
    validate_checksum(backup)
    return snapshot


def validate_checksum(backup):
    checksum = backup["sha256"]
    if not isinstance(checksum, str) or not re.fullmatch(r"[0-9a-f]{64}", checksum):
        raise ValueError("Invalid backup checksum")
    content = {key: value for key, value in backup.items() if key != "sha256"}
    if not hmac.compare_digest(checksum, digest(content)):
        raise ValueError("Backup checksum mismatch")


def write_verified_backup(path, backup, validate):
    validate(backup)
    with open(path, "x", encoding="utf-8", newline="\n") as stream:
        json.dump(backup, stream, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    if read_backup(path, validate) != backup:
        raise ValueError("Saved backup verification mismatch")


def write_backup(path, snapshot, validate):
    write_verified_backup(path, make_backup(snapshot), validate)


def read_backup(path, validate):
    with open(path, encoding="utf-8") as stream:
        content = stream.read(MAX_BACKUP_CHARS + 1)
    if len(content) > MAX_BACKUP_CHARS:
        raise ValueError("Backup file is too large")
    try:
        backup = json.loads(content)
    except RecursionError as error:
        raise ValueError("Backup JSON is nested too deeply") from error
    validate(backup)
    return backup


def _validate_full_snapshot(snapshot):
    if not isinstance(snapshot, dict):
        raise ValueError("Invalid snapshot fields")
    device = snapshot.get("device")
    if not isinstance(device, str) or device not in FULL_LAYOUTS:
        raise ValueError("Unsupported backup device or EEPROM layout")
    return validate_snapshot(snapshot, device, FULL_LAYOUTS[device], FULL_EEPROM_SIZE)


def _validate_transaction_id(transaction_id):
    if (not isinstance(transaction_id, str)
            or not re.fullmatch(r"[0-9a-f]{32}", transaction_id)
            or transaction_id == "0" * 32):
        raise ValueError("Invalid recovery transaction ID")


def make_full_before_backup(snapshot, transaction_id):
    _validate_full_snapshot(snapshot)
    _validate_transaction_id(transaction_id)
    backup = {
        "format": "rfpm-full-before-backup",
        "version": 1,
        "exported_at": datetime.now(timezone.utc).isoformat(),
        "transaction_id": transaction_id,
        "snapshot": snapshot.copy(),
    }
    backup["sha256"] = digest(backup)
    return backup


def validate_full_before_backup(backup):
    if not isinstance(backup, dict) or set(backup) != {
        "format", "version", "exported_at", "transaction_id", "snapshot", "sha256"
    }:
        raise ValueError("Invalid full before-image backup fields")
    if (backup["format"] != "rfpm-full-before-backup"
            or type(backup["version"]) is not int or backup["version"] != 1):
        raise ValueError("Unsupported full before-image backup format")
    if not isinstance(backup["exported_at"], str):
        raise ValueError("Invalid backup timestamp")
    _validate_transaction_id(backup["transaction_id"])
    snapshot = _validate_full_snapshot(backup["snapshot"])
    validate_checksum(backup)
    return snapshot


def verify_full_before_backup(backup, expected_snapshot, transaction_id):
    snapshot = validate_full_before_backup(backup)
    _validate_full_snapshot(expected_snapshot)
    _validate_transaction_id(transaction_id)
    if backup["transaction_id"] != transaction_id:
        raise ValueError("Recovery transaction ID mismatch")
    if snapshot != expected_snapshot:
        raise ValueError("Full before-image backup does not match the expected snapshot")
    return snapshot


def write_full_before_backup(path, snapshot, transaction_id):
    backup = make_full_before_backup(snapshot, transaction_id)
    write_verified_backup(path, backup, validate_full_before_backup)


def read_full_before_backup(path):
    return read_backup(path, validate_full_before_backup)
