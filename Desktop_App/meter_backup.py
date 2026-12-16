"""Read-only backup client for the experimental wattmeter snapshot protocol."""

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


PROTOCOL = "RFPM_METER_V1"
LAYOUT = "meter-v1"
IMAGE_SIZE = 904
CHUNK_SIZE = 64
BYTE_FIELDS = (
    ("Operating mode", 0x02), ("Selected band", 0x03), ("Serial data output", 0x04),
    ("Temperature maximum", 0x0d), ("Meter ID", 0x0e),
    ("Input translation", 0x30), ("Port A translation", 0x31),
    ("Port B translation", 0x32), ("Port C translation", 0x33),
    ("Disable OTRSP band changes", 0x34), ("PTT input polarity", 0x35),
    ("PTT output polarity", 0x36), ("CW output polarity", 0x37),
    ("Port A PTT mode", 0x38), ("Port B PTT mode", 0x39),
    ("Port C PTT mode", 0x3a), ("Ethernet enabled", 0x3b),
    ("Ethernet data output", 0x3c), ("Legacy subnet byte", 0x3d),
    ("Legacy local IP byte", 0x3e), ("Legacy destination IP byte", 0x3f),
)
TEXT_FIELDS = (
    ("High voltage maximum (stored ASCII)", 0x05, 4),
    ("14V maximum (stored ASCII)", 0x09, 4),
    ("Callsign (stored ASCII)", 0x10, 7),
    ("Current maximum (stored ASCII)", 0x17, 4),
    ("High voltage calibration x100 (stored ASCII)", 0x1b, 4),
    ("14V calibration x100 (stored ASCII)", 0x20, 4),
    ("Current calibration x100 (stored ASCII)", 0x24, 4),
    ("Temperature calibration x1000 (stored ASCII)", 0x28, 4),
    ("Current zero offset (stored ASCII)", 0x2c, 4),
)
BAND_FIELDS = (
    ("Name", 0, 12, "name"),
    ("Forward coupling", 12, 4, "float"),
    ("Forward slope", 16, 4, "float"),
    ("Forward offset", 20, 4, "float"),
    ("Reflected coupling", 24, 4, "float"),
    ("Reflected slope", 28, 4, "float"),
    ("Reflected offset", 32, 4, "float"),
    ("Input pattern", 36, 1, "byte"),
    ("Port A output pattern", 37, 1, "byte"),
    ("Port B output pattern", 38, 1, "byte"),
    ("Port C output pattern", 39, 1, "byte"),
)


def parse_packet(packet, nonce, protocol=PROTOCOL):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Meter response is not ASCII") from error
    fields = text.split(",")
    if fields[0] != protocol:
        raise ValueError(
            "The meter returned an unexpected response. It may not have the experimental "
            "snapshot firmware. Older firmware may redirect telemetry; send a read-only command "
            "from the intended desktop to reclaim it."
        )
    if len(fields) < 3 or not re.fullmatch(r"[0-9a-f]{8}", fields[-1]):
        raise ValueError("Invalid meter response")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(fields[-1], expected):
        raise ValueError("Meter response checksum mismatch")
    if fields[1] == "ERROR":
        raise ValueError("Meter rejected the snapshot request")
    if fields[1] == "INTERLOCK" and len(fields) == 3:
        raise ValueError("Meter recovery interlock is active; snapshot unavailable")
    if fields[1] != nonce:
        return None
    return fields[:-1]


def exchange(sock, command, nonce, offset=None, protocol=PROTOCOL):
    request = f"{protocol},{command},{nonce}"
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
            fields = parse_packet(packet, nonce, protocol=protocol)
            if fields is None:
                continue
            if len(fields) < 3:
                raise ValueError("Invalid meter response fields")
            state = fields[2]
            if state == "DATA":
                if len(fields) != 9:
                    raise ValueError("Invalid meter snapshot chunk")
                if command != "GET" or fields[7] != str(offset):
                    continue
                return fields
            if len(fields) != 3:
                raise ValueError("Invalid meter status response")
            if state in ("BUSY", "EXPIRED", "CHANGED", "INVALID", "BAD_OFFSET"):
                raise ValueError(f"Meter snapshot failed: {state}")
            if command == "START" and state in ("CAPTURING", "READY"):
                return fields
            if command == "GET" and state in ("CAPTURING", "READY"):
                continue
            raise ValueError(f"Unexpected meter snapshot status: {state}")
    raise TimeoutError("Meter did not respond; snapshot-capable firmware is required")


def read_meter(host, port=7941):
    snapshot = _read_snapshot(host, port, LAYOUT)
    return {
        "device": snapshot["device"],
        "layout": snapshot["layout"],
        "firmware": snapshot["firmware"],
        "hardware_id": snapshot["hardware_id"],
        "eeprom_offset": 0,
        "eeprom_hex": snapshot["image_hex"],
    }


def _close_snapshot(sock, protocol, nonce):
    request = f"{protocol},CLOSE,{nonce}\n".encode("ascii")
    for _ in range(3):
        try:
            sock.send(request)
            until = time.monotonic() + 0.3
            while time.monotonic() < until:
                sock.settimeout(max(0.001, until - time.monotonic()))
                try:
                    packet = sock.recv(512)
                except socket.timeout:
                    break
                try:
                    fields = parse_packet(packet, nonce, protocol=protocol)
                except ValueError:
                    continue
                if fields is not None and len(fields) == 3 and fields[2] in ("CLOSED", "EXPIRED"):
                    return
        except OSError as error:
            print(f"Warning: could not close meter snapshot session: {error}", file=sys.stderr)
            return


def _read_snapshot(host, port, expected_layout, protocol=PROTOCOL):
    kind = "EEPROM" if expected_layout == LAYOUT else "configuration file"
    nonce = secrets.token_hex(8)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        session_established = False
        try:
            deadline = time.monotonic() + 120
            busy_deadline = time.monotonic() + 16.0
            while True:
                try:
                    fields = exchange(sock, "START", nonce, protocol=protocol)
                except ValueError as error:
                    if (not session_established and str(error) == "Meter snapshot failed: BUSY"
                            and time.monotonic() < busy_deadline):
                        time.sleep(0.5)
                        continue
                    raise
                session_established = True
                if fields[2] == "READY":
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError("Meter snapshot capture did not complete")
                time.sleep(0.1)

            chunks = []
            identity = None
            for offset in range(0, IMAGE_SIZE, CHUNK_SIZE):
                fields = exchange(sock, "GET", nonce, offset, protocol=protocol)
                _, _, _, layout, firmware, hardware_id, size, _, image_hex = fields
                if layout != expected_layout or size != str(IMAGE_SIZE):
                    raise ValueError(f"Unsupported meter {kind} layout")
                if not re.fullmatch(r"[a-zA-Z0-9.+_-]{1,48}", firmware):
                    raise ValueError("Invalid meter firmware identifier")
                if not re.fullmatch(r"[0-9a-f]{12}", hardware_id):
                    raise ValueError("Invalid meter hardware identifier")
                current = (layout, firmware, hardware_id)
                if identity is not None and current != identity:
                    raise ValueError("Meter identity changed during snapshot")
                identity = current
                length = min(CHUNK_SIZE, IMAGE_SIZE - offset)
                if not re.fullmatch(rf"[0-9a-f]{{{length * 2}}}", image_hex):
                    raise ValueError("Invalid meter snapshot chunk length or encoding")
                chunks.append(image_hex)
            image = "".join(chunks)
            if not image.startswith("47"):
                raise ValueError(f"Meter {kind} is uninitialized")
            return {
                "device": "meter",
                "layout": layout,
                "firmware": firmware,
                "hardware_id": hardware_id,
                "image_hex": image,
            }
        finally:
            if session_established:
                _close_snapshot(sock, protocol, nonce)


def validate_backup(backup):
    return eeprom_backup.validate_backup(backup, "meter", LAYOUT, IMAGE_SIZE)


def write_backup(path, snapshot):
    eeprom_backup.write_backup(path, snapshot, validate_backup)


def read_backup(path):
    return eeprom_backup.read_backup(path, validate_backup)


def _fields():
    yield from ((name, offset, 1, "byte") for name, offset in BYTE_FIELDS)
    yield from ((name, offset, size, "text") for name, offset, size in TEXT_FIELDS)
    for band in range(21):
        for name, offset, size, kind in BAND_FIELDS:
            yield (f"Band {band:02d} {name}", 64 + band * 40 + offset, size, kind)


def _format_field(data, kind):
    if kind == "byte":
        return f"{data[0]} (0x{data[0]:02x})"
    if kind == "float":
        return f"{struct.unpack('<f', data)[0]:.9g}"
    if kind == "name":
        data = data.split(b"\0", 1)[0]
    return repr(data.decode("ascii", errors="backslashreplace"))


def describe_backups(first, second=None):
    return _describe_backups(first, second, validate_backup, "eeprom_hex", "EEPROM",
                             "Saved EEPROM only; unsaved RAM edits are not included.")


def _field_label(name, offset, image_key):
    if image_key == "image_hex" and offset in (2, 3, 4, 60):
        return f"{name} (file byte, not current state)"
    return name


def _describe_backups(first, second, validate, image_key, medium, note):
    first_snapshot = validate(first)
    first_image = bytes.fromhex(first_snapshot[image_key])
    lines = [
        f"Meter {medium} backup (checksum valid; calibration values are not validated)",
        note,
        f"Captured: {first['captured_at']}",
        f"Hardware: {first_snapshot['hardware_id']}",
        f"Firmware: {first_snapshot['firmware']}",
        f"Layout: {first_snapshot['layout']}",
        "",
        "Decoded saved fields:",
    ]
    for name, offset, size, field_kind in _fields():
        label = _field_label(name, offset, image_key)
        lines.append(f"{label}: {_format_field(first_image[offset:offset + size], field_kind)}")
    medium = "configuration" if image_key == "image_hex" else "EEPROM"
    lines.extend(("", f"All saved {medium} bytes:"))
    for offset in range(0, IMAGE_SIZE, 16):
        lines.append(f"0x{offset:04x}: {first_image[offset:offset + 16].hex(' ')}")

    if second is not None:
        second_snapshot = validate(second)
        second_image = bytes.fromhex(second_snapshot[image_key])
        lines.extend(("", "Comparison with second backup (checksum valid)",
                      f"Captured: {second['captured_at']}",
                      f"Hardware: {second_snapshot['hardware_id']}",
                      f"Firmware: {second_snapshot['firmware']}"))
        if first_snapshot["hardware_id"] != second_snapshot["hardware_id"]:
            lines.append("WARNING: backups are from different devices.")
        changed_fields = []
        for name, offset, size, field_kind in _fields():
            before, after = first_image[offset:offset + size], second_image[offset:offset + size]
            if before != after:
                label = _field_label(name, offset, image_key)
                changed_fields.append(
                    f"{label}: {_format_field(before, field_kind)} -> {_format_field(after, field_kind)} "
                    f"(bytes {before.hex()} -> {after.hex()})"
                )
        lines.extend(("", "Changed decoded fields:" if changed_fields else "No decoded fields changed."))
        lines.extend(changed_fields)
        byte_changes = [f"0x{offset:04x}: {before:02x} -> {after:02x}"
                        for offset, (before, after) in
                        enumerate(zip(first_image, second_image)) if before != after]
        lines.extend(("", f"Changed {medium} bytes:" if byte_changes else f"No {medium} bytes changed."))
        lines.extend(byte_changes)
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="Wattmeter IPv4 address")
    parser.add_argument("output", help="New backup JSON file (existing files are not overwritten)")
    parser.add_argument("--port", type=int, default=7941, help="Wattmeter UDP port (default: 7941)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    try:
        snapshot = read_meter(args.host, args.port)
        write_backup(args.output, snapshot)
    except (OSError, ValueError) as error:
        print(f"Meter backup failed: {error}", file=sys.stderr)
        return 1
    print(f"Saved meter {snapshot['hardware_id']} EEPROM backup to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
