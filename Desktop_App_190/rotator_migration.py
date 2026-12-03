"""Experimental, explicitly confirmed UDP migration of legacy rotator settings."""

import secrets
import socket

import eeprom_restore
import rotator_backup


PROTOCOL = "RFPM_MIGRATE_V1"


class MigrationOutcomeUnknown(OSError):
    """The request may have changed flash; do not retry blindly."""


def _uncertain_migration(host, port, saved, reason):
    detail = rotator_backup.describe_uncertain_active_configuration(host, port, saved)
    return MigrationOutcomeUnknown(f"Migration outcome unknown: {reason}. {detail} Do not retry blindly.")


def parse_response(packet, nonce, hardware_id):
    return rotator_backup.parse_maintenance_response(
        packet, PROTOCOL, nonce, hardware_id,
        {"IMPORTED", "IMPORTED_ACK", "ALREADY", "WRONG_DEVICE", "BLOCKED", "INVALID",
         "MISMATCH", "UNAVAILABLE", "UNKNOWN"})


def migrate(host, port, original_path, current_path, *, confirmed, original_snapshot=None,
            saved_snapshot=None):
    """Import only an independently backed-up, still-matching legacy image."""
    if confirmed is not True:
        raise ValueError("Explicit migration confirmation is required")
    original = eeprom_restore.read_validated_rotator_backup(original_path)
    saved = eeprom_restore.read_validated_rotator_backup(current_path)
    if original != original_snapshot or saved != saved_snapshot:
        raise ValueError("A backup changed after confirmation; start again")
    if (original["hardware_id"], original["eeprom_hex"]) != (saved["hardware_id"], saved["eeprom_hex"]):
        raise ValueError("Saved backups do not match")
    live = rotator_backup.read_legacy_rotator(host, port)
    if (live["hardware_id"], live["eeprom_hex"]) != (saved["hardware_id"], saved["eeprom_hex"]):
        raise ValueError("Live legacy settings no longer match the verified backup")

    nonce = secrets.token_hex(8)
    request = f"{PROTOCOL},{nonce},{saved['hardware_id']},{saved['eeprom_hex']}".encode("ascii")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(3)
        try:
            if sock.send(request) != len(request):
                raise OSError("Short migration request write")
        except OSError as error:
            raise MigrationOutcomeUnknown(f"Migration outcome unknown: {error}") from error
        try:
            result = parse_response(sock.recv(512), nonce, saved["hardware_id"])
        except TimeoutError as error:
            raise _uncertain_migration(host, port, saved, f"migration reply not received: {error}") from error
        except (OSError, ValueError) as error:
            raise MigrationOutcomeUnknown(f"Migration outcome unknown: {error}") from error
        if result == "IMPORTED_ACK":
            try:
                rotator_backup.send_maintenance_ack(sock, nonce)
            except (OSError, ValueError) as error:
                raise _uncertain_migration(host, port, saved,
                                           f"reply acknowledgement was not confirmed: {error}") from error
    if result in ("UNKNOWN", "UNAVAILABLE"):
        raise MigrationOutcomeUnknown(f"Migration outcome unknown: device reports {result}")
    if result not in ("IMPORTED", "IMPORTED_ACK", "ALREADY"):
        raise ValueError(f"Migration rejected: {result}")
    try:
        return rotator_backup.verify_active_configuration(host, port, saved)
    except (OSError, ValueError) as error:
        raise MigrationOutcomeUnknown(f"Could not verify active configuration: {error}") from error
