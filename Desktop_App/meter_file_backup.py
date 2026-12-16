"""Read-only meter configuration-file backups and maintenance helpers."""

from datetime import datetime, timezone
import hmac
import re
import secrets
import socket
import sys
import time
import zlib

import eeprom_backup
import eeprom_restore
import meter_backup
import recovery_status


LAYOUT = "meter-file-v1"
LEGACY_PROTOCOL = "RFPM_METER_LEGACY_V1"
HISTORY_PROTOCOL = "RFPM_METER_HISTORY_V1"


def read_meter_file(host, port=7941):
    return meter_backup._read_snapshot(host, port, LAYOUT)


def read_ready_meter_file(host, port=7941):
    """Capture the active file snapshot while recovery status remains READY."""
    before = recovery_status.read_status("meter", host, port)
    if before["state"] != "READY":
        raise ValueError(f"Meter configuration is not ready: {before['state']}")
    snapshot = read_meter_file(host, port)
    after = recovery_status.read_status("meter", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Meter identity or storage state changed during capture")
    return snapshot


def read_legacy_meter(host, port=7941):
    """Read legacy EEPROM only from a blank or unprovisioned file-config meter."""
    before = recovery_status.read_status("meter", host, port)
    if before["state"] not in ("BLANK", "UNPROVISIONED"):
        raise ValueError(f"Legacy capture requires blank or unprovisioned storage, not {before['state']}")
    raw = meter_backup._read_snapshot(host, port, meter_backup.LAYOUT, protocol=LEGACY_PROTOCOL)
    snapshot = {
        "device": raw["device"],
        "layout": raw["layout"],
        "firmware": raw["firmware"],
        "hardware_id": raw["hardware_id"],
        "eeprom_offset": 0,
        "eeprom_hex": raw["image_hex"],
    }
    after = recovery_status.read_status("meter", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Meter identity or storage state changed during legacy capture")
    return snapshot


def _parse_history_packet(packet, version, nonce):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Meter history response is not ASCII") from error
    fields = text.split(",")
    if len(fields) < 3 or fields[0] != HISTORY_PROTOCOL or not re.fullmatch(r"[0-9a-f]{8}", fields[-1]):
        raise ValueError("Invalid meter history response")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(fields[-1], expected):
        raise ValueError("Meter history response checksum mismatch")
    if len(fields) == 3 and fields[1] == "ERROR":
        raise ValueError("Meter rejected the history request")
    if len(fields) < 5 or fields[1] != str(version):
        return None
    if fields[2] != nonce:
        return None
    return fields[:-1]


def _history_exchange(sock, version, command, nonce, offset=None):
    request = f"{HISTORY_PROTOCOL},{version},{command},{nonce}"
    if offset is not None:
        request += f",{offset}"
    for _ in range(3):
        sock.send((request + "\n").encode("ascii"))
        until = time.monotonic() + 0.75
        while time.monotonic() < until:
            sock.settimeout(max(0.001, until - time.monotonic()))
            try:
                packet = sock.recv(512)
            except socket.timeout:
                break
            fields = _parse_history_packet(packet, version, nonce)
            if fields is None:
                continue
            state = fields[3]
            if state == "DATA":
                if len(fields) != 10:
                    raise ValueError("Invalid meter history chunk")
                if command != "GET" or fields[8] != str(offset):
                    continue
                return fields
            if len(fields) != 4:
                raise ValueError("Invalid meter history status response")
            if state in ("INTERLOCK", "BUSY", "EXPIRED", "UNAVAILABLE", "BAD_OFFSET"):
                raise ValueError(f"Meter history snapshot failed: {state}")
            if command == "START" and state == "READY":
                return fields
            raise ValueError(f"Unexpected meter history status: {state}")
    raise TimeoutError("Meter did not respond to history snapshot request")


def read_history_meter(host, port, version):
    """Capture a read-only history version (1..5) from a file-config meter."""
    if type(version) is not int or not 1 <= version <= 5:
        raise ValueError("History version must be between 1 and 5")
    before = recovery_status.read_status("meter", host, port)
    if before["state"] not in ("READY", "INVALID_IMAGE"):
        raise ValueError(f"Meter history is unavailable in state: {before['state']}")
    nonce = secrets.token_hex(8)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        session_established = False
        try:
            _history_exchange(sock, version, "START", nonce)
            session_established = True
            chunks = []
            identity = None
            for offset in range(0, meter_backup.IMAGE_SIZE, meter_backup.CHUNK_SIZE):
                fields = _history_exchange(sock, version, "GET", nonce, offset)
                _, _, _, _, layout, firmware, hardware_id, size, _, image_hex = fields
                if layout != LAYOUT or size != str(meter_backup.IMAGE_SIZE):
                    raise ValueError("Unsupported meter history layout")
                if not re.fullmatch(r"[a-zA-Z0-9.+_-]{1,48}", firmware):
                    raise ValueError("Invalid meter firmware identifier")
                if not re.fullmatch(r"[0-9a-f]{12}", hardware_id):
                    raise ValueError("Invalid meter hardware identifier")
                current = (layout, firmware, hardware_id)
                if identity is not None and current != identity:
                    raise ValueError("Meter identity changed during history snapshot")
                identity = current
                length = min(meter_backup.CHUNK_SIZE, meter_backup.IMAGE_SIZE - offset)
                if not re.fullmatch(rf"[0-9a-f]{{{length * 2}}}", image_hex):
                    raise ValueError("Invalid meter history chunk length or encoding")
                chunks.append(image_hex)
            image = "".join(chunks)
            if not image.startswith("47"):
                raise ValueError("Meter history configuration is uninitialized")
            snapshot = {
                "device": "meter",
                "layout": layout,
                "firmware": firmware,
                "hardware_id": hardware_id,
                "image_hex": image,
            }
        finally:
            if session_established:
                close_req = f"{HISTORY_PROTOCOL},{version},CLOSE,{nonce}\n".encode("ascii")
                for _ in range(3):
                    try:
                        sock.send(close_req)
                        until = time.monotonic() + 0.3
                        while time.monotonic() < until:
                            sock.settimeout(max(0.001, until - time.monotonic()))
                            try:
                                packet = sock.recv(512)
                            except socket.timeout:
                                break
                            try:
                                fields = _parse_history_packet(packet, version, nonce)
                            except ValueError:
                                continue
                            if fields is not None and len(fields) == 4 and fields[3] in ("CLOSED", "EXPIRED"):
                                break
                        else:
                            continue
                        break
                    except OSError as error:
                        print(f"Warning: could not close meter history session: {error}", file=sys.stderr)
                        break
    after = recovery_status.read_status("meter", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Meter identity or storage state changed during history capture")
    return snapshot


def parse_maintenance_response(packet, protocol, nonce, hardware_id, allowed):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Maintenance response is not ASCII") from error
    fields = text.split(",")
    if len(fields) != 5 or fields[0] != protocol or fields[1] != nonce or fields[2] != hardware_id:
        raise ValueError("Unexpected maintenance response")
    if not re.fullmatch(r"[0-9a-f]{8}", fields[4]):
        raise ValueError("Invalid maintenance response checksum")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(fields[4], expected):
        raise ValueError("Maintenance response checksum mismatch")
    if fields[3] not in allowed:
        raise ValueError("Unrecognized maintenance response")
    return fields[3]


def send_maintenance_ack(sock, nonce):
    acknowledgement = f"RFPM_MAINT_ACK_V1,{nonce}".encode("ascii")
    if sock.send(acknowledgement) != len(acknowledgement):
        raise OSError("Short maintenance acknowledgement write")
    sock.settimeout(2)
    if sock.recv(512) != acknowledgement + b",ACCEPTED":
        raise ValueError("Invalid maintenance acknowledgement confirmation")


def verify_active_configuration(host, port, hardware_id, expected_image_hex, timeout=15):
    deadline = time.monotonic() + timeout
    last_error = "meter did not become ready"
    while time.monotonic() < deadline:
        try:
            status = recovery_status.read_status("meter", host, port)
            if status["hardware_id"] != hardware_id:
                raise ValueError("Meter identity changed during verification")
            if status["state"] == "READY":
                actual = read_meter_file(host, port)
                if actual["hardware_id"] != hardware_id or actual["image_hex"] != expected_image_hex:
                    raise ValueError("Active meter configuration does not match the expected backup")
                return actual
            if status["state"] not in ("BLANK", "UNPROVISIONED", "PENDING", "UNAVAILABLE"):
                raise ValueError(f"Meter entered {status['state']}")
            last_error = f"meter reports {status['state']}"
        except OSError as error:
            last_error = str(error)
        time.sleep(min(0.25, max(0, deadline - time.monotonic())))
    raise TimeoutError(last_error)


def describe_uncertain_active_configuration(host, port, hardware_id, expected_image_hex):
    try:
        verify_active_configuration(host, port, hardware_id, expected_image_hex, timeout=30)
    except (OSError, ValueError) as error:
        return f"Read-only verification could not confirm the requested image: {error}"
    return ("Read-only verification found the requested image and matching meter READY; "
            "this does not prove which operation wrote it.")


def read_validated_candidate(path, return_repairs=False):
    """Read and structurally validate a meter file or legacy EEPROM backup.

    Legacy EEPROM backups (`meter-v1`) are deterministically sanitized for
    NaN/Inf calibration values, zero slopes, and uninitialized bands before
    validation so they can be restored into v3.1+ file-backed meters.
    """
    repairs = []
    try:
        snapshot = read_backup(path)["snapshot"]
        image_bytes = bytes.fromhex(snapshot["image_hex"])
    except ValueError:
        snapshot = meter_backup.read_backup(path)["snapshot"]
        image_bytes, repairs = eeprom_restore.sanitize_legacy_meter_image(
            bytes.fromhex(snapshot["eeprom_hex"]))
    eeprom_restore.validate_candidate_image("meter", image_bytes)
    result = {
        "device": "meter",
        "layout": LAYOUT,
        "firmware": snapshot["firmware"],
        "hardware_id": snapshot["hardware_id"],
        "image_hex": image_bytes.hex(),
    }
    if return_repairs:
        return result, repairs
    return result


def validate_backup(backup):
    if not isinstance(backup, dict) or set(backup) != {
        "format", "version", "captured_at", "snapshot", "sha256"
    }:
        raise ValueError("Invalid configuration backup fields")
    if (backup["format"] != "rfpm-meter-config-backup"
            or type(backup["version"]) is not int or backup["version"] != 1):
        raise ValueError("Unsupported configuration backup format")
    if not isinstance(backup["captured_at"], str):
        raise ValueError("Invalid backup timestamp")
    snapshot = backup["snapshot"]
    if not isinstance(snapshot, dict) or set(snapshot) != {
        "device", "layout", "firmware", "hardware_id", "image_hex"
    }:
        raise ValueError("Invalid configuration snapshot fields")
    if snapshot["device"] != "meter" or snapshot["layout"] != LAYOUT:
        raise ValueError("Unsupported meter configuration layout")
    eeprom_backup.validate_identity(snapshot, "meter", LAYOUT)
    image = snapshot["image_hex"]
    if (not isinstance(image, str)
            or not re.fullmatch(rf"[0-9a-f]{{{meter_backup.IMAGE_SIZE * 2}}}", image)
            or not image.startswith("47")):
        raise ValueError("Invalid or uninitialized configuration image")
    eeprom_backup.validate_checksum(backup)
    return snapshot


def write_backup(path, snapshot):
    backup = {
        "format": "rfpm-meter-config-backup",
        "version": 1,
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "snapshot": snapshot,
    }
    backup["sha256"] = eeprom_backup.digest(backup)
    eeprom_backup.write_verified_backup(path, backup, validate_backup)


def read_backup(path):
    return eeprom_backup.read_backup(path, validate_backup)


def describe_backups(first, second=None):
    return meter_backup._describe_backups(
        first, second, validate_backup, "image_hex", "configuration file",
        "Saved file only; unsaved edits and current EEPROM operating state are not included.")
