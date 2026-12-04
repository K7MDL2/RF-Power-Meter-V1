"""Check Teensy 4.1 firmware HEX data addresses against recovery flash."""

import argparse
import re
import sys


FLASH_START = 0x60000000
RECOVERY_START = 0x60740000


def check_hex(path):
    """Validate HEX records and reject data outside the permitted flash range."""
    base = 0
    eof = False
    first = None
    end = 0
    data_bytes = 0
    try:
        with open(path, encoding="ascii") as stream:
            for number, line in enumerate(stream, 1):
                line = line.rstrip("\r\n")
                if eof:
                    raise ValueError(f"Data after HEX EOF at line {number}")
                if not re.fullmatch(r":[0-9a-fA-F]+", line) or len(line) > 521:
                    raise ValueError(f"Invalid HEX record at line {number}")
                try:
                    record = bytes.fromhex(line[1:])
                except ValueError as error:
                    raise ValueError(f"Invalid HEX record at line {number}") from error
                if len(record) < 5 or len(record) != record[0] + 5 or sum(record) & 0xff:
                    raise ValueError(f"Invalid HEX length or checksum at line {number}")
                count, address, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
                payload = record[4:-1]
                if kind == 0:
                    if not count or address + count > 0x10000:
                        raise ValueError(f"Invalid HEX data record at line {number}")
                    start = base + address
                    stop = start + count
                    if start < FLASH_START or stop > RECOVERY_START:
                        raise ValueError(f"HEX data outside permitted program flash at line {number}")
                    first = start if first is None else min(first, start)
                    end = max(end, stop)
                    data_bytes += count
                elif kind == 1:
                    if count or address:
                        raise ValueError(f"Invalid HEX EOF at line {number}")
                    eof = True
                elif kind in (2, 4):
                    if count != 2 or address:
                        raise ValueError(f"Invalid HEX address record at line {number}")
                    base = int.from_bytes(payload, "big") << (4 if kind == 2 else 16)
                elif kind in (3, 5):
                    if count != 4 or address:
                        raise ValueError(f"Invalid HEX start-address record at line {number}")
                else:
                    raise ValueError(f"Unsupported HEX record at line {number}")
    except UnicodeDecodeError as error:
        raise ValueError("Firmware HEX is not ASCII") from error
    if not eof or first is None:
        raise ValueError("Firmware HEX must contain data and an EOF record")
    return {"first_address": first, "end_address": end, "data_bytes": data_bytes}


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check firmware HEX addresses against recovery flash.")
    parser.add_argument("firmware", help="Teensy 4.1 Intel HEX file")
    args = parser.parse_args(argv)
    try:
        result = check_hex(args.firmware)
    except (OSError, ValueError) as error:
        print(f"Firmware HEX check failed: {error}", file=sys.stderr)
        return 1
    print(f"HEX data: 0x{result['first_address']:08x}-0x{result['end_address'] - 1:08x} "
          f"({result['data_bytes']} bytes)")
    print("Address check only; not firmware verification or authorization to upload.")
    print("Do not upload while recovery is pending; uploader erase behavior is not verified.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
