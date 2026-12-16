"""Experimental, explicitly confirmed chunked UDP restore of a meter configuration file."""

import secrets
import socket
import zlib

import eeprom_restore
import meter_backup
import meter_file_backup


PROTOCOL = "RFPM_METER_RESTORE_V1"
CHUNK_SIZE = 32


class RestoreOutcomeUnknown(OSError):
    """The request may have changed flash; do not retry blindly."""


def _uncertain_restore(host, port, candidate, reason):
    detail = meter_file_backup.describe_uncertain_active_configuration(
        host, port, candidate["hardware_id"], candidate["image_hex"])
    return RestoreOutcomeUnknown(
        f"Restore outcome unknown: {reason}. {detail} Do not retry blindly.")


def prepare(host, port, candidate_path, before_path):
    candidate = meter_file_backup.read_validated_candidate(candidate_path)
    current = meter_file_backup.read_ready_meter_file(host, port)
    if candidate["hardware_id"] != current["hardware_id"]:
        raise ValueError("Backup hardware ID does not match the target meter")
    eeprom_restore.validate_candidate_image("meter", bytes.fromhex(current["image_hex"]))
    meter_file_backup.write_backup(before_path, current)
    return candidate, current


def prepare_history(host, port, version, candidate_path, before_path):
    current = meter_file_backup.read_ready_meter_file(host, port)
    candidate = meter_file_backup.read_history_meter(host, port, version)
    after = meter_file_backup.read_ready_meter_file(host, port)
    if current != after:
        raise ValueError("Active meter configuration changed during history capture")
    if candidate["hardware_id"] != current["hardware_id"]:
        raise ValueError("History hardware ID does not match the target meter")
    eeprom_restore.validate_candidate_image("meter", bytes.fromhex(candidate["image_hex"]))
    eeprom_restore.validate_candidate_image("meter", bytes.fromhex(current["image_hex"]))
    meter_file_backup.write_backup(candidate_path, candidate)
    meter_file_backup.write_backup(before_path, current)
    return candidate, current


def _exchange(sock, message, nonce, hardware_id, allowed):
    for _ in range(5):
        if sock.send(message) != len(message):
            raise OSError("Short restore request write")
        try:
            packet = sock.recv(512)
        except socket.timeout:
            continue
        return meter_file_backup.parse_maintenance_response(
            packet, PROTOCOL, nonce, hardware_id, allowed)
    raise TimeoutError("Meter did not respond to restore message")


def restore(host, port, candidate_path, before_path, *, confirmed, candidate_snapshot=None,
            before_snapshot=None, history_version=None, on_status=None):
    def _report(msg):
        if callable(on_status):
            on_status(msg)

    if confirmed is not True:
        raise ValueError("Explicit restore confirmation is required")
    _report("Validating local backups...")
    candidate = meter_file_backup.read_validated_candidate(candidate_path)
    before = meter_file_backup.read_validated_candidate(before_path)
    if candidate != candidate_snapshot or before != before_snapshot:
        raise ValueError("A backup changed after confirmation; start again")
    if candidate["hardware_id"] != before["hardware_id"]:
        raise ValueError("Backup hardware IDs do not match")
    _report("Verifying live meter configuration...")
    live = meter_file_backup.read_ready_meter_file(host, port)
    if (live["hardware_id"], live["image_hex"]) != (before["hardware_id"], before["image_hex"]):
        raise ValueError("Active configuration no longer matches the verified before-image")
    if history_version is not None:
        selected = meter_file_backup.read_history_meter(host, port, history_version)
        if (selected["hardware_id"], selected["image_hex"]) != (candidate["hardware_id"], candidate["image_hex"]):
            raise ValueError("Selected history version changed after confirmation")

    hardware_id = before["hardware_id"]
    before_bytes = bytes.fromhex(before["image_hex"])
    cand_bytes = bytes.fromhex(candidate["image_hex"])
    before_crc = f"{zlib.crc32(before_bytes):08x}"
    cand_crc = f"{zlib.crc32(cand_bytes):08x}"

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(0.5)
        _report("Starting restore session...")
        probe_nonce = secrets.token_hex(8)
        probe = f"{PROTOCOL},{probe_nonce},CAP\n".encode("ascii")
        _exchange(sock, probe, probe_nonce, hardware_id, {"CAPABLE"})

        nonce = secrets.token_hex(8)
        begin_msg = f"{PROTOCOL},{nonce},{hardware_id},BEGIN,{before_crc},{cand_crc}\n".encode("ascii")
        begin_res = _exchange(sock, begin_msg, nonce, hardware_id,
                              {"READY", "BUSY", "WRONG_DEVICE", "BLOCKED", "MISMATCH"})
        if begin_res != "READY":
            raise ValueError(f"Restore rejected at BEGIN: {begin_res}")

        try:
            offsets = list(range(0, meter_backup.IMAGE_SIZE, CHUNK_SIZE))
            total_chunks = len(offsets)
            for idx, offset in enumerate(offsets, 1):
                _report(f"Uploading chunk {idx}/{total_chunks}...")
                chunk_hex = cand_bytes[offset:offset + CHUNK_SIZE].hex()
                chunk_msg = f"{PROTOCOL},{nonce},CHUNK,{offset},{chunk_hex}\n".encode("ascii")
                chunk_res = _exchange(sock, chunk_msg, nonce, hardware_id,
                                      {"ACK", "BUSY", "EXPIRED", "BAD_OFFSET", "INVALID", "MISMATCH"})
                if chunk_res != "ACK":
                    raise ValueError(f"Restore chunk {offset} rejected: {chunk_res}")
        except (OSError, ValueError):
            try:
                sock.send(f"{PROTOCOL},{nonce},ABORT\n".encode("ascii"))
            except OSError:
                pass
            raise

        _report("Committing configuration to flash...")
        commit_msg = f"{PROTOCOL},{nonce},{hardware_id},COMMIT,{before_crc},{cand_crc}\n".encode("ascii")
        result = None
        last_timeout = None
        for attempt_timeout in (3.0, 4.0):
            sock.settimeout(attempt_timeout)
            try:
                if sock.send(commit_msg) != len(commit_msg):
                    raise OSError("Short restore commit write")
            except OSError as error:
                raise RestoreOutcomeUnknown(f"Restore outcome unknown: {error}") from error
            try:
                result = meter_file_backup.parse_maintenance_response(
                    sock.recv(512), PROTOCOL, nonce, hardware_id,
                    {"RESTORED", "RESTORED_ACK", "UNCHANGED", "WRONG_DEVICE", "BLOCKED",
                     "MISMATCH", "INVALID", "EXPIRED", "BUSY", "UNKNOWN"})
                break
            except TimeoutError as error:
                last_timeout = error
                continue
            except (OSError, ValueError) as error:
                raise RestoreOutcomeUnknown(f"Restore outcome unknown: {error}") from error
        if result is None:
            raise _uncertain_restore(host, port, candidate,
                                     f"restore reply not received: {last_timeout}") from last_timeout
        if result == "RESTORED_ACK":
            try:
                meter_file_backup.send_maintenance_ack(sock, nonce)
            except (OSError, ValueError) as error:
                raise _uncertain_restore(host, port, candidate,
                                         f"reply acknowledgement was not confirmed: {error}") from error
    if result == "UNKNOWN":
        raise RestoreOutcomeUnknown("Restore outcome unknown: meter reported a storage failure")
    if result not in ("RESTORED", "RESTORED_ACK", "UNCHANGED"):
        raise ValueError(f"Restore rejected: {result}")
    _report("Waiting for meter reboot and verifying active file...")
    try:
        return meter_file_backup.verify_active_configuration(
            host, port, hardware_id, candidate["image_hex"])
    except (OSError, ValueError) as error:
        raise RestoreOutcomeUnknown(f"Could not verify active configuration: {error}") from error
