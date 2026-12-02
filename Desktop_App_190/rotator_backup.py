"""Read-only EEPROM backup for the experimental Teensy rotator snapshot protocol."""

import argparse
import hmac
import re
import secrets
import socket
import struct
import sys
import zlib

import eeprom_backup
from eeprom_backup import MAX_BACKUP_CHARS, make_backup


PROTOCOL = "RFPM_SNAPSHOT_V1"
LAYOUT = "rotator-v1"
IMAGE_SIZE = 18
SETTING_NAMES = (
    "ADC low counts", "ADC high counts", "CW limit", "CCW limit",
    "Start position", "Stall distance", "Stall timeout (ms)", "Stop band", "Offset",
)


def parse_response(packet, nonce):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Rotator snapshot is not ASCII") from error
    fields = text.split(",")
    if fields == [PROTOCOL, "ERROR"]:
        raise ValueError("Rotator rejected the snapshot request or EEPROM is uninitialized")
    if fields == [PROTOCOL, "INTERLOCK"]:
        raise ValueError("Rotator recovery interlock is active; snapshot unavailable")
    if len(fields) != 7 or fields[0] != PROTOCOL or fields[1] != nonce:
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
    nonce = secrets.token_hex(8)
    request = f"{PROTOCOL},{nonce}".encode("ascii")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(0.75)
        for _ in range(3):
            sock.send(request)
            try:
                packet = sock.recv(512)
            except socket.timeout:
                continue
            return parse_response(packet, nonce)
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
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    try:
        snapshot = read_rotator(args.host, args.port)
        write_backup(args.output, snapshot)
    except (OSError, ValueError) as error:
        print(f"Rotator backup failed: {error}", file=sys.stderr)
        return 1
    print(f"Saved rotator {snapshot['hardware_id']} EEPROM backup to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
