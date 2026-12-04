"""Experimental, explicitly confirmed UDP restore of a rotator configuration file."""

import secrets
import socket

import eeprom_restore
import rotator_backup


PROTOCOL = "RFPM_FILE_RESTORE_V1"


class RestoreOutcomeUnknown(OSError):
    """The request may have changed flash; do not retry blindly."""


def _uncertain_restore(host, port, candidate, reason):
    detail = rotator_backup.describe_uncertain_active_configuration(host, port, candidate)
    return RestoreOutcomeUnknown(
        f"Restore outcome unknown: {reason}. {detail} Do not retry blindly.")


def prepare(host, port, candidate_path, before_path):
    candidate = eeprom_restore.read_validated_rotator_backup(candidate_path)
    current = rotator_backup.read_ready_rotator(host, port)
    if candidate["hardware_id"] != current["hardware_id"]:
        raise ValueError("Backup hardware ID does not match the target device")
    eeprom_restore.validate_candidate_image("rotator", bytes.fromhex(current["eeprom_hex"]))
    rotator_backup.write_backup(before_path, current)
    return candidate, current


def prepare_history(host, port, version, candidate_path, before_path):
    current = rotator_backup.read_ready_rotator(host, port)
    candidate = rotator_backup.read_history_rotator(host, port, version)
    after = rotator_backup.read_ready_rotator(host, port)
    if current != after:
        raise ValueError("Active configuration changed during history capture")
    if candidate["hardware_id"] != current["hardware_id"]:
        raise ValueError("History hardware ID does not match the target device")
    eeprom_restore.validate_candidate_image("rotator", bytes.fromhex(candidate["eeprom_hex"]))
    eeprom_restore.validate_candidate_image("rotator", bytes.fromhex(current["eeprom_hex"]))
    rotator_backup.write_backup(candidate_path, candidate)
    rotator_backup.write_backup(before_path, current)
    return candidate, current


def restore(host, port, candidate_path, before_path, *, confirmed, candidate_snapshot=None,
            before_snapshot=None, history_version=None):
    if confirmed is not True:
        raise ValueError("Explicit restore confirmation is required")
    candidate = eeprom_restore.read_validated_rotator_backup(candidate_path)
    before = eeprom_restore.read_validated_rotator_backup(before_path)
    if candidate != candidate_snapshot or before != before_snapshot:
        raise ValueError("A backup changed after confirmation; start again")
    if candidate["hardware_id"] != before["hardware_id"]:
        raise ValueError("Backup hardware IDs do not match")
    live = rotator_backup.read_ready_rotator(host, port)
    if (live["hardware_id"], live["eeprom_hex"]) != (before["hardware_id"], before["eeprom_hex"]):
        raise ValueError("Active configuration no longer matches the verified before-image")
    if history_version is not None:
        selected = rotator_backup.read_history_rotator(host, port, history_version)
        if (selected["hardware_id"], selected["eeprom_hex"]) != (candidate["hardware_id"], candidate["eeprom_hex"]):
            raise ValueError("Selected history version changed after confirmation")

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(3)
        probe_nonce = secrets.token_hex(8)
        probe = f"{PROTOCOL},{probe_nonce},CAP".encode("ascii")
        if sock.send(probe) != len(probe):
            raise OSError("Short restore capability request write")
        rotator_backup.parse_maintenance_response(
            sock.recv(512), PROTOCOL, probe_nonce, before["hardware_id"], {"CAPABLE"})
        nonce = secrets.token_hex(8)
        request = (f"{PROTOCOL},{nonce},{before['hardware_id']},"
                   f"{before['eeprom_hex']},{candidate['eeprom_hex']}").encode("ascii")
        try:
            if sock.send(request) != len(request):
                raise OSError("Short restore request write")
        except OSError as error:
            raise RestoreOutcomeUnknown(f"Restore outcome unknown: {error}") from error
        try:
            result = rotator_backup.parse_maintenance_response(
                sock.recv(512), PROTOCOL, nonce, before["hardware_id"],
                {"RESTORED", "RESTORED_ACK", "UNCHANGED", "WRONG_DEVICE", "BLOCKED",
                 "MISMATCH", "INVALID", "UNKNOWN"})
        except TimeoutError as error:
            raise _uncertain_restore(host, port, candidate, f"restore reply not received: {error}") from error
        except (OSError, ValueError) as error:
            raise RestoreOutcomeUnknown(f"Restore outcome unknown: {error}") from error
        if result == "RESTORED_ACK":
            try:
                rotator_backup.send_maintenance_ack(sock, nonce)
            except (OSError, ValueError) as error:
                raise _uncertain_restore(host, port, candidate,
                                         f"reply acknowledgement was not confirmed: {error}") from error
    if result == "UNKNOWN":
        raise RestoreOutcomeUnknown("Restore outcome unknown: controller reported a storage failure")
    if result not in ("RESTORED", "RESTORED_ACK", "UNCHANGED"):
        raise ValueError(f"Restore rejected: {result}")
    try:
        return rotator_backup.verify_active_configuration(host, port, candidate)
    except (OSError, ValueError) as error:
        raise RestoreOutcomeUnknown(f"Could not verify active configuration: {error}") from error
