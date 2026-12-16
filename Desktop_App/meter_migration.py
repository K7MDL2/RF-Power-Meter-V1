"""Experimental, explicitly confirmed UDP migration of legacy meter EEPROM to file 0."""

import secrets
import socket
import zlib

import eeprom_restore
import meter_backup
import meter_file_backup


PROTOCOL = "RFPM_METER_MIGRATE_V1"


class MigrationOutcomeUnknown(OSError):
    """The request may have changed flash; do not retry blindly."""


def _uncertain_migration(host, port, saved, reason):
    detail = meter_file_backup.describe_uncertain_active_configuration(
        host, port, saved["hardware_id"], saved["eeprom_hex"])
    return MigrationOutcomeUnknown(
        f"Migration outcome unknown: {reason}. {detail} Do not retry blindly.")


def parse_response(packet, nonce, hardware_id):
    return meter_file_backup.parse_maintenance_response(
        packet, PROTOCOL, nonce, hardware_id,
        {"IMPORTED", "IMPORTED_ACK", "ALREADY", "WRONG_DEVICE", "BLOCKED", "INVALID",
         "MISMATCH", "UNAVAILABLE", "UNKNOWN"})


def _read_validated_legacy(path):
    snapshot = meter_backup.read_backup(path)["snapshot"]
    raw = bytes.fromhex(snapshot["eeprom_hex"])
    sanitized, _repairs = eeprom_restore.sanitize_legacy_meter_image(raw)
    eeprom_restore.validate_candidate_image("meter", sanitized)
    return snapshot


def expected_migrated_image_hex(eeprom_hex):
    sanitized, _repairs = eeprom_restore.sanitize_legacy_meter_image(bytes.fromhex(eeprom_hex))
    eeprom_restore.validate_candidate_image("meter", sanitized)
    return sanitized.hex()


def migrate(host, port, original_path, current_path, *, confirmed, original_snapshot=None,
            saved_snapshot=None):
    """Import only an independently backed-up, still-matching legacy meter EEPROM image."""
    if confirmed is not True:
        raise ValueError("Explicit migration confirmation is required")
    original = _read_validated_legacy(original_path)
    saved = _read_validated_legacy(current_path)
    if original != original_snapshot or saved != saved_snapshot:
        raise ValueError("A backup changed after confirmation; start again")
    if (original["hardware_id"], original["eeprom_hex"]) != (saved["hardware_id"], saved["eeprom_hex"]):
        raise ValueError("Saved backups do not match")
    live = meter_file_backup.read_legacy_meter(host, port)
    if (live["hardware_id"], live["eeprom_hex"]) != (saved["hardware_id"], saved["eeprom_hex"]):
        raise ValueError("Live legacy settings no longer match the verified backup")

    raw_bytes = bytes.fromhex(saved["eeprom_hex"])
    expected_hex = expected_migrated_image_hex(saved["eeprom_hex"])
    expected_saved = dict(saved, eeprom_hex=expected_hex)
    image_crc = f"{zlib.crc32(raw_bytes):08x}"
    nonce = secrets.token_hex(8)
    request = f"{PROTOCOL},{nonce},{saved['hardware_id']},{image_crc}\n".encode("ascii")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(10)
        try:
            if sock.send(request) != len(request):
                raise OSError("Short migration request write")
        except OSError as error:
            raise MigrationOutcomeUnknown(f"Migration outcome unknown: {error}") from error
        try:
            result = parse_response(sock.recv(512), nonce, saved["hardware_id"])
        except TimeoutError as error:
            raise _uncertain_migration(host, port, expected_saved,
                                       f"migration reply not received: {error}") from error
        except (OSError, ValueError) as error:
            raise MigrationOutcomeUnknown(f"Migration outcome unknown: {error}") from error
        if result == "IMPORTED_ACK":
            try:
                meter_file_backup.send_maintenance_ack(sock, nonce)
            except (OSError, ValueError) as error:
                raise _uncertain_migration(host, port, expected_saved,
                                           f"reply acknowledgement was not confirmed: {error}") from error
    if result in ("UNKNOWN", "UNAVAILABLE"):
        raise MigrationOutcomeUnknown(f"Migration outcome unknown: meter reports {result}")
    if result not in ("IMPORTED", "IMPORTED_ACK", "ALREADY"):
        raise ValueError(f"Migration rejected: {result}")
    try:
        return meter_file_backup.verify_active_configuration(
            host, port, saved["hardware_id"], expected_hex)
    except (OSError, ValueError) as error:
        raise MigrationOutcomeUnknown(f"Could not verify active configuration: {error}") from error
