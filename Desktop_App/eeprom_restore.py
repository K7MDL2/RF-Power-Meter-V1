"""Read-only preflight for a future EEPROM restore."""

import argparse
import math
import re
import struct
import sys

import eeprom_backup
import meter_backup
import rotator_backup


def _numeric_setting_valid(raw):
    try:
        text = raw.split(b"\0", 1)[0].decode("ascii").strip(" \t\n\r\v\f")
    except UnicodeDecodeError:
        return False
    decimal = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?"
    hexadecimal = (r"[+-]?0[xX](?:[0-9a-fA-F]+(?:\.[0-9a-fA-F]*)?|\.[0-9a-fA-F]+)"
                   r"(?:[pP][+-]?[0-9]+)?")
    try:
        if re.fullmatch(decimal, text):
            value = float(text)
        elif re.fullmatch(hexadecimal, text):
            value = float.fromhex(text)
        else:
            return False
        return math.isfinite(struct.unpack("<f", struct.pack("<f", value))[0])
    except (OverflowError, ValueError):
        return False


DEFAULT_LEGACY_SLOPE_BITS = 0xBCCCCCCD  # -0.025f nominal AD8307 log-detector slope
_HF_BAND_NAMES = (b"160M", b"80M", b"60M", b"40M", b"30M", b"20M", b"17M", b"15M", b"12M", b"10M")
_VHF_BAND_NAMES = (b"6M", b"2M", b"1.25M", b"70cm", b"33cm", b"23cm", b"13cm", b"9cm", b"6cm", b"3cm")


def _band_name_equals(slot_bytes, expected):
    return len(expected) < 12 and slot_bytes[:len(expected)] == expected and slot_bytes[len(expected)] == 0


def _encode_band_name(name_bytes):
    clipped = name_bytes[:11]
    return clipped + b"\x00" * (12 - len(clipped))


def sanitize_legacy_meter_image(image):
    """Deterministically repair legacy meter-v1 images: remap old 11-band
    layouts (HF + 50MHz..10GHz with slots 11..20 erased 0xFF) onto the 21-band
    table (filling 160M..10M from HF and moving 50MHz..10GHz into 6M..3cm),
    and repair NaN/Inf calibration values, zero slopes, invalid numeric
    settings, out-of-range selected band, and unterminated/0xFF band names.

    Matches RFPM_RestoreValidation::sanitize_legacy_meter_v1() byte-for-byte.
    Returns (sanitized_bytes, repairs_list).
    """
    if len(image) != 904 or image[0] != ord("G"):
        return bytes(image), []
    buf = bytearray(image)
    repairs = []

    legacy_11band = (
        _band_name_equals(buf[64:76], b"HF")
        and (_band_name_equals(buf[104:116], b"50MHz") or _band_name_equals(buf[104:116], b"6M"))
        and all(buf[64 + b * 40:64 + b * 40 + 12] == b"\xff" * 12 for b in range(11, 21))
    )
    if legacy_11band:
        hf_entry = bytes(buf[64:104])
        old_vhf = [bytes(buf[64 + (1 + i) * 40:64 + (2 + i) * 40]) for i in range(10)]
        for i in range(10):
            dst = 64 + (11 + i) * 40
            buf[dst:dst + 40] = old_vhf[i]
            buf[dst:dst + 12] = _encode_band_name(_VHF_BAND_NAMES[i])
        for i in range(10):
            dst = 64 + (1 + i) * 40
            buf[dst:dst + 40] = hf_entry
            buf[dst:dst + 12] = _encode_band_name(_HF_BAND_NAMES[i])
        if 1 <= buf[3] <= 10:
            buf[3] += 10
        elif buf[3] >= 11:
            buf[3] = 0
        repairs.append("remapped legacy 11-band table onto 21-band layout (160M-10M from HF, 50MHz-10GHz -> 6M-3cm)")

    if buf[3] >= 21:
        buf[3] = 0
        repairs.append("selected band index clamped to 0")

    for offset in (5, 9, 23, 27, 32, 36, 40, 44):
        if not _numeric_setting_valid(buf[offset:offset + 4]):
            buf[offset:offset + 4] = b"1.00"
            repairs.append(f"invalid numeric setting at 0x{offset:04x} -> 1.00")

    for band in range(21):
        base = 64 + band * 40
        if b"\0" not in buf[base:base + 12]:
            if buf[base:base + 12] == b"\xff" * 12:
                buf[base:base + 12] = _encode_band_name(b"UNUSED")
                repairs.append(f"band {band} uninitialized name -> UNUSED")
            else:
                buf[base + 11] = 0
                repairs.append(f"band {band} unterminated name -> NUL-terminated")
        for field in range(12, 33, 4):
            offset = base + field
            bits = struct.unpack_from("<I", buf, offset)[0]
            non_finite = (bits & 0x7f800000) == 0x7f800000
            is_slope = field in (16, 28)
            zero_slope = is_slope and (bits & 0x7fffffff) == 0
            if non_finite or zero_slope:
                struct.pack_into("<I", buf, offset,
                                 DEFAULT_LEGACY_SLOPE_BITS if is_slope else 0)
                if is_slope:
                    repairs.append(f"band {band} slope at 0x{offset:04x} -> -0.025")
                else:
                    repairs.append(f"band {band} non-finite cal at 0x{offset:04x} -> 0.0")

    return bytes(buf), repairs


def validate_candidate_image(device, image):
    if device == "meter":
        if len(image) != 904 or image[0] != ord("G"):
            raise ValueError("Invalid or uninitialized meter image")
        if image[3] >= 21:
            raise ValueError("Invalid selected band at EEPROM offset 0x0003")
        for offset in (5, 9, 23, 27, 32, 36, 40, 44):
            if not _numeric_setting_valid(image[offset:offset + 4]):
                raise ValueError(f"Invalid numeric setting at EEPROM offset 0x{offset:04x}")
        for band in range(21):
            base = 64 + band * 40
            if b"\0" not in image[base:base + 12]:
                raise ValueError(f"Unterminated band name at EEPROM offset 0x{base:04x}")
            for field in range(12, 33, 4):
                offset = base + field
                bits = struct.unpack_from("<I", image, offset)[0]
                if bits & 0x7f800000 == 0x7f800000:
                    raise ValueError(f"Non-finite calibration at EEPROM offset 0x{offset:04x}")
                if field in (16, 28) and bits & 0x7fffffff == 0:
                    raise ValueError(f"Zero calibration slope at EEPROM offset 0x{offset:04x}")
    elif device == "rotator":
        if len(image) != 18 or image[0] != ord("G"):
            raise ValueError("Invalid or uninitialized rotator image")
        if image[2:4] == image[4:6]:
            raise ValueError("Equal rotator ADC endpoints at EEPROM offset 0x0002")
    else:
        raise ValueError("Unsupported restore device")


def prepare_restore(device, host, port, candidate_path, pre_restore_path):
    if device == "meter":
        client = meter_backup
        read_snapshot = client.read_meter
    elif device == "rotator":
        client = rotator_backup
        read_snapshot = client.read_rotator
    else:
        raise ValueError("Unsupported restore device")

    candidate = client.read_backup(candidate_path)
    candidate_snapshot = client.validate_backup(candidate)
    validate_candidate_image(device, bytes.fromhex(candidate_snapshot["eeprom_hex"]))
    current_snapshot = read_snapshot(host, port)
    client.validate_backup(eeprom_backup.make_backup(current_snapshot))
    if candidate_snapshot["hardware_id"] != current_snapshot["hardware_id"]:
        raise ValueError("Backup hardware ID does not match the target device")

    client.write_backup(pre_restore_path, current_snapshot)
    return candidate_snapshot, current_snapshot


def prepare_rotator_file_migration(host, port, original_path, current_path):
    """Compare legacy EEPROM with a pre-upload backup; never write the device."""
    original = rotator_backup.validate_backup(rotator_backup.read_backup(original_path))
    validate_candidate_image("rotator", bytes.fromhex(original["eeprom_hex"]))
    current = rotator_backup.read_legacy_rotator(host, port)
    if original["hardware_id"] != current["hardware_id"]:
        raise ValueError("Backup hardware ID does not match the target device")
    if original["eeprom_hex"] != current["eeprom_hex"]:
        raise ValueError("Legacy EEPROM bytes do not match the pre-upload backup")
    rotator_backup.write_backup(current_path, current)
    return original, current


def read_validated_rotator_backup(path):
    snapshot = rotator_backup.validate_backup(rotator_backup.read_backup(path))
    validate_candidate_image("rotator", bytes.fromhex(snapshot["eeprom_hex"]))
    return snapshot


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Read-only restore preflight; does not write device EEPROM.")
    parser.add_argument("device", choices=("meter", "rotator"))
    parser.add_argument("host", help="Target device IPv4 address or hostname")
    parser.add_argument("candidate", help="Existing backup to check")
    parser.add_argument("pre_restore_backup", help="New file for the current device backup")
    parser.add_argument("--port", type=int, help="UDP port (default: 7941 meter, 7946 rotator)")
    args = parser.parse_args(argv)
    port = args.port if args.port is not None else (7941 if args.device == "meter" else 7946)
    if not 1 <= port <= 65535:
        parser.error("port must be between 1 and 65535")
    if args.device == "meter":
        print("The meter must have snapshot-capable firmware; older firmware may redirect telemetry.",
              file=sys.stderr)
    try:
        candidate, current = prepare_restore(
            args.device, args.host, port, args.candidate, args.pre_restore_backup)
    except (OSError, ValueError) as error:
        print(f"Preflight failed: {error}. Any new backup file may be incomplete or unverified.",
              file=sys.stderr)
        return 1
    print(f"Backup and target hardware IDs match: {current['hardware_id']}")
    print(f"Backup firmware: {candidate['firmware']}; target firmware: {current['firmware']}")
    print(f"Verified current EEPROM backup: {args.pre_restore_backup}")
    print("Read-only preflight only: no restore was performed. Recheck before any future restore.")
    print("Hardware IDs are not authenticated; calibration, limits and physical safety were not checked.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
