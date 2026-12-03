"""Read-only EEPROM backup for the experimental Teensy rotator snapshot protocol."""

import argparse
import hmac
import re
import secrets
import socket
import struct
import sys
import time
import zlib

import eeprom_backup
import recovery_status
from eeprom_backup import MAX_BACKUP_CHARS, make_backup


PROTOCOL = "RFPM_SNAPSHOT_V1"
LEGACY_PROTOCOL = "RFPM_LEGACY_V1"
HISTORY_PROTOCOL = "RFPM_HISTORY_V1"
LAYOUT = "rotator-v1"
IMAGE_SIZE = 18
SETTING_NAMES = (
    "ADC low counts", "ADC high counts", "CW limit", "CCW limit",
    "Start position", "Stall distance", "Stall timeout (ms)", "Stop band", "Offset",
)


def parse_response(packet, nonce, protocol=PROTOCOL, version=None):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Rotator snapshot is not ASCII") from error
    fields = text.split(",")
    if fields == [protocol, "ERROR"]:
        raise ValueError("Rotator rejected the snapshot request or EEPROM is uninitialized")
    if fields == [protocol, "INTERLOCK"]:
        raise ValueError("Rotator recovery interlock is active; snapshot unavailable")
    if fields == [protocol, "UNAVAILABLE"]:
        raise ValueError("Rotator history version is missing, invalid, or unavailable")
    if version is not None:
        if len(fields) != 8 or fields[0] != protocol or fields[1] != str(version):
            raise ValueError("Unexpected rotator history version")
        fields.pop(1)
    if len(fields) != 7 or fields[0] != protocol or fields[1] != nonce:
        raise ValueError("Unexpected rotator snapshot response")
    _, _, layout, firmware, hardware_id, image_hex, checksum = fields
    if layout != LAYOUT:
        raise ValueError("Unsupported rotator EEPROM layout")
    if not re.fullmatch(r"[a-zA-Z0-9.+_-]{1,48}", firmware):
        raise ValueError("Invalid rotator firmware identifier")
    if not re.fullmatch(r"[0-9a-f]{12}", hardware_id):
        raise ValueError("Invalid rotator hardware identifier")
    if not re.fullmatch(rf"[0-9a-f]{{{IMAGE_SIZE * 2}}}", image_hex) or not image_hex.startswith("47"):
        raise ValueError("Invalid or uninitialized rotator EEPROM image")
    if not re.fullmatch(r"[0-9a-f]{8}", checksum):
        raise ValueError("Invalid rotator snapshot checksum")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(checksum, expected):
        raise ValueError("Rotator snapshot checksum mismatch")
    return {
        "device": "rotator",
        "layout": layout,
        "firmware": firmware,
        "hardware_id": hardware_id,
        "eeprom_offset": 0,
        "eeprom_hex": image_hex,
    }


def read_rotator(host, port=7946):
    return _read_snapshot(host, port, PROTOCOL)


def read_legacy_rotator(host, port=7946):
    """Read legacy EEPROM only from an unprovisioned file-config controller."""
    before = recovery_status.read_status("rotator", host, port)
    if before["state"] not in ("BLANK", "UNPROVISIONED"):
        raise ValueError(f"Legacy capture requires blank or unprovisioned storage, not {before['state']}")
    snapshot = _read_snapshot(host, port, LEGACY_PROTOCOL)
    after = recovery_status.read_status("rotator", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Rotator identity or storage state changed during legacy capture")
    return snapshot


def read_ready_rotator(host, port=7946):
    """Capture a snapshot while recovery status remains ready."""
    before = recovery_status.read_status("rotator", host, port)
    if before["state"] != "READY":
        raise ValueError(f"Rotator configuration is not ready: {before['state']}")
    snapshot = read_rotator(host, port)
    after = recovery_status.read_status("rotator", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Rotator identity or storage state changed during capture")
    return snapshot


def read_history_rotator(host, port, version):
    if type(version) is not int or not 1 <= version <= 5:
        raise ValueError("History version must be between 1 and 5")
    before = recovery_status.read_status("rotator", host, port)
    if before["state"] != "READY":
        raise ValueError(f"Rotator configuration is not ready: {before['state']}")
    snapshot = _read_snapshot(host, port, HISTORY_PROTOCOL, version)
    after = recovery_status.read_status("rotator", host, port)
    if after != before or snapshot["hardware_id"] != before["hardware_id"]:
        raise ValueError("Rotator identity or storage state changed during history capture")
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


def verify_active_configuration(host, port, expected, timeout=15):
    deadline = time.monotonic() + timeout
    last_error = "device did not become ready"
    while time.monotonic() < deadline:
        try:
            status = recovery_status.read_status("rotator", host, port)
            if status["hardware_id"] != expected["hardware_id"]:
                raise ValueError("Device identity changed during verification")
            if status["state"] == "READY":
                actual = read_rotator(host, port)
                if (actual["hardware_id"] != expected["hardware_id"] or
                        actual["eeprom_hex"] != expected["eeprom_hex"]):
                    raise ValueError("Active configuration does not match the saved backup")
                return actual
            if status["state"] not in ("BLANK", "UNPROVISIONED", "PENDING", "UNAVAILABLE"):
                raise ValueError(f"Device entered {status['state']}")
            last_error = f"device reports {status['state']}"
        except OSError as error:
            last_error = str(error)
        time.sleep(min(0.25, max(0, deadline - time.monotonic())))
    raise TimeoutError(last_error)


def describe_uncertain_active_configuration(host, port, expected):
    try:
        verify_active_configuration(host, port, expected, timeout=30)
    except (OSError, ValueError) as error:
        return f"Read-only verification could not confirm the requested image: {error}"
    return ("Read-only verification found the requested image and matching device READY; "
            "this does not prove which operation wrote it.")


def _read_snapshot(host, port, protocol, version=None):
    nonce = secrets.token_hex(8)
    request = (f"{protocol},{version},{nonce}" if version is not None else
               f"{protocol},{nonce}").encode("ascii")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(0.75)
        for _ in range(3):
            sock.send(request)
            try:
                packet = sock.recv(512)
            except socket.timeout:
                continue
            return parse_response(packet, nonce, protocol, version)
    raise TimeoutError("Rotator did not respond; snapshot-capable firmware is required")


def validate_backup(backup):
    return eeprom_backup.validate_backup(backup, "rotator", LAYOUT, IMAGE_SIZE)


def write_backup(path, snapshot):
    eeprom_backup.write_backup(path, snapshot, validate_backup)


def read_backup(path):
    return eeprom_backup.read_backup(path, validate_backup)


def describe_backups(first, second=None):
    first_snapshot = validate_backup(first)
    first_image = bytes.fromhex(first_snapshot["eeprom_hex"])
    first_values = struct.unpack_from("<5HBHBh", first_image, 2)
    lines = [
        "Rotator EEPROM backup (checksum valid)",
        f"Captured: {first['captured_at']}",
        f"Hardware: {first_snapshot['hardware_id']}",
        f"Firmware: {first_snapshot['firmware']}",
        f"Layout: {first_snapshot['layout']}",
        "",
    ]
    lines.extend(f"{name}: {value}" for name, value in zip(SETTING_NAMES, first_values))
    lines.extend(("", f"EEPROM bytes: {first_snapshot['eeprom_hex']}"))

    if second is not None:
        second_snapshot = validate_backup(second)
        second_image = bytes.fromhex(second_snapshot["eeprom_hex"])
        second_values = struct.unpack_from("<5HBHBh", second_image, 2)
        lines.extend(("", "Comparison with second backup (checksum valid)",
                      f"Captured: {second['captured_at']}",
                      f"Hardware: {second_snapshot['hardware_id']}",
                      f"Firmware: {second_snapshot['firmware']}"))
        if first_snapshot["hardware_id"] != second_snapshot["hardware_id"]:
            lines.append("WARNING: backups are from different devices.")
        changed = [(name, before, after) for name, before, after in
                   zip(SETTING_NAMES, first_values, second_values) if before != after]
        lines.append("")
        if changed:
            lines.extend(f"{name}: {before} -> {after}" for name, before, after in changed)
        else:
            lines.append("No decoded settings changed.")
        byte_changes = [f"0x{offset:02x}: {before:02x} -> {after:02x}"
                        for offset, (before, after) in
                        enumerate(zip(first_image, second_image)) if before != after]
        lines.extend(("", "Changed EEPROM bytes:" if byte_changes else "No EEPROM bytes changed."))
        lines.extend(byte_changes)
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="Rotator IPv4 address")
    parser.add_argument("output", help="New backup JSON file (existing files are not overwritten)")
    parser.add_argument("--port", type=int, default=7946, help="Rotator UDP port (default: 7946)")
    parser.add_argument("--legacy", action="store_true",
                        help="Capture legacy EEPROM from blank or unprovisioned file-config firmware")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    if args.legacy:
        print("Use only with experimental file-config firmware; older firmware may change "
              "rotator ownership. Device identity is not authenticated.", file=sys.stderr)
    try:
        snapshot = (read_legacy_rotator if args.legacy else read_rotator)(args.host, args.port)
        write_backup(args.output, snapshot)
    except (OSError, ValueError) as error:
        print(f"Rotator backup failed: {error}", file=sys.stderr)
        return 1
    print(f"Saved rotator {snapshot['hardware_id']} {'legacy EEPROM' if args.legacy else 'configuration'} backup to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
