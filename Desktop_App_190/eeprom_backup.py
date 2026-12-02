"""Shared file format for read-only EEPROM backups."""

from datetime import datetime, timezone
import hashlib
import hmac
import json
import os
import re


MAX_BACKUP_CHARS = 16384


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


def validate_backup(backup, device, layout, image_size):
    if not isinstance(backup, dict) or set(backup) != {
        "format", "version", "captured_at", "snapshot", "sha256"
    }:
        raise ValueError("Invalid backup fields")
    if backup["format"] != "rfpm-eeprom-backup" or type(backup["version"]) is not int or backup["version"] != 1:
        raise ValueError("Unsupported backup format")
    if not isinstance(backup["captured_at"], str):
        raise ValueError("Invalid backup timestamp")
    snapshot = backup["snapshot"]
    if not isinstance(snapshot, dict) or set(snapshot) != {
        "device", "layout", "firmware", "hardware_id", "eeprom_offset", "eeprom_hex"
    }:
        raise ValueError("Invalid snapshot fields")
    if snapshot["device"] != device or snapshot["layout"] != layout:
        raise ValueError("Unsupported backup device or EEPROM layout")
    if not isinstance(snapshot["firmware"], str) or not re.fullmatch(r"[a-zA-Z0-9.+_-]{1,48}", snapshot["firmware"]):
        raise ValueError("Invalid backup firmware identifier")
    if not isinstance(snapshot["hardware_id"], str) or not re.fullmatch(r"[0-9a-f]{12}", snapshot["hardware_id"]):
        raise ValueError("Invalid backup hardware identifier")
    image = snapshot["eeprom_hex"]
    if type(snapshot["eeprom_offset"]) is not int or snapshot["eeprom_offset"] != 0:
        raise ValueError("Invalid EEPROM offset")
    if not isinstance(image, str) or not re.fullmatch(rf"[0-9a-f]{{{image_size * 2}}}", image) or not image.startswith("47"):
        raise ValueError("Invalid or uninitialized backup EEPROM image")
    checksum = backup["sha256"]
    if not isinstance(checksum, str) or not re.fullmatch(r"[0-9a-f]{64}", checksum):
        raise ValueError("Invalid backup checksum")
    content = {key: value for key, value in backup.items() if key != "sha256"}
    if not hmac.compare_digest(checksum, digest(content)):
        raise ValueError("Backup checksum mismatch")
    return snapshot


def write_backup(path, snapshot, validate):
    backup = make_backup(snapshot)
    validate(backup)
    with open(path, "x", encoding="utf-8", newline="\n") as stream:
        json.dump(backup, stream, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    if read_backup(path, validate) != backup:
        raise ValueError("Saved backup verification mismatch")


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
