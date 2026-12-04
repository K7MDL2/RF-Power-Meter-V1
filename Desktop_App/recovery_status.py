"""Read-only status client for experimental recovery-interlock firmware."""

import argparse
import hmac
import math
import re
import secrets
import socket
import sys
import time
import zlib

PROTOCOL = "RFPM_RECOVERY_V1"
STATES = {"UNAVAILABLE", "BLANK", "UNPROVISIONED", "PENDING", "ERROR", "INVALID_IMAGE", "READY",
          "RECOVERY_REQUIRED"}


def parse_response(packet, nonce, device):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Recovery status response is not ASCII") from error
    fields = text.split(",")
    if len(fields) < 3 or fields[0] != PROTOCOL or not re.fullmatch(r"[0-9a-f]{8}", fields[-1]):
        raise ValueError("Invalid recovery status response")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(fields[-1], expected):
        raise ValueError("Recovery status checksum mismatch")
    if len(fields) == 3 and fields[1] == "ERROR":
        raise ValueError("Device rejected the recovery status request")
    if len(fields) != 6:
        raise ValueError("Invalid recovery status fields")
    if fields[1] != nonce:
        return None
    if fields[2] != f"{device}-v1":
        raise ValueError("Recovery status device layout does not match")
    if not re.fullmatch(r"[0-9a-f]{12}", fields[3]) or fields[4] not in STATES:
        raise ValueError("Invalid recovery status identity or state")
    return {"layout": fields[2], "hardware_id": fields[3], "state": fields[4]}


def read_status(device, host, port):
    if device not in ("meter", "rotator"):
        raise ValueError("Unsupported recovery status device")
    nonce = secrets.token_hex(8)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        for _ in range(3):
            sock.send(f"{PROTOCOL},{nonce}\n".encode("ascii"))
            deadline = time.monotonic() + 0.75
            while time.monotonic() < deadline:
                sock.settimeout(max(0.001, deadline - time.monotonic()))
                try:
                    packet = sock.recv(512)
                except socket.timeout:
                    break
                if device == "rotator" and packet == b"RTR1-BUSY":
                    raise ValueError(
                        f"Rotator {host}:{port} replied RTR1-BUSY. Another caller may own "
                        "control, or the firmware may not support recovery status")
                try:
                    result = parse_response(packet, nonce, device)
                except ValueError as error:
                    raise ValueError(
                        f"{error} from {host}:{port}; check the target and its "
                        "experimental recovery firmware") from error
                if result is not None:
                    return result
    raise TimeoutError("Recovery status unavailable; experimental interlock firmware is required")


def read_usb_status(device, port, timeout=2.0):
    """Query boot status over an already-open, exclusively owned serial port.

    The caller must configure nonblocking reads and a finite write timeout
    before opening the port. This function never opens it or changes RTS/DTR.
    The endpoint is experimental, unauthenticated, and not integrated into
    firmware; use only with independently verified compatible firmware.
    """
    if device not in ("meter", "rotator"):
        raise ValueError("Unsupported recovery status device")
    if (not isinstance(timeout, (int, float)) or isinstance(timeout, bool)
            or not math.isfinite(timeout) or timeout <= 0):
        raise ValueError("Invalid USB recovery status timeout")
    write_timeout = port.write_timeout
    if (not port.is_open or port.timeout != 0 or isinstance(write_timeout, bool)
            or not isinstance(write_timeout, (int, float)) or not math.isfinite(write_timeout)
            or not 0 < write_timeout <= timeout):
        raise ValueError("USB recovery status requires an open, exclusive nonblocking serial port "
                         "with a finite write timeout")
    nonce = secrets.token_hex(8)
    request = f"{PROTOCOL},{nonce}\n".encode("ascii")
    deadline = time.monotonic() + timeout
    if port.write(request) != len(request):
        raise OSError("Short USB recovery status request write")
    line = bytearray()
    while time.monotonic() < deadline:
        byte = port.read(1)
        if time.monotonic() >= deadline:
            break
        if byte == b"":
            time.sleep(min(0.01, max(0.0, deadline - time.monotonic())))
            continue
        if not isinstance(byte, bytes) or len(byte) != 1:
            raise OSError("Invalid USB serial read")
        if byte == b"\n":
            result = parse_response(bytes(line), nonce, device)
            if result is not None:
                return result
            line.clear()
        else:
            if not 0x20 <= byte[0] <= 0x7e or len(line) >= 126:
                raise ValueError("Invalid or oversized USB recovery status response")
            line.extend(byte)
    raise TimeoutError("USB recovery status unavailable; experimental firmware is required")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Read experimental recovery-interlock boot status.")
    parser.add_argument("device", choices=("meter", "rotator"))
    parser.add_argument("host")
    parser.add_argument("--port", type=int, help="UDP port (default: 7941 meter, 7946 rotator)")
    args = parser.parse_args(argv)
    port = args.port if args.port is not None else (7941 if args.device == "meter" else 7946)
    if not 1 <= port <= 65535:
        parser.error("port must be between 1 and 65535")
    print("Use only with experimental interlock firmware: older firmware may redirect telemetry "
          "or change rotator ownership.", file=sys.stderr)
    try:
        result = read_status(args.device, args.host, port)
    except (OSError, ValueError) as error:
        print(f"Recovery status failed: {error}", file=sys.stderr)
        return 1
    print(f"Device: {result['layout']}  Hardware ID: {result['hardware_id']}  Boot status: {result['state']}")
    if result["state"] == "RECOVERY_REQUIRED":
        if args.device == "meter":
            print("A retained restore binding requires configuration recovery; "
                  "the recovery interface is not available for this meter build. "
                  "Keep equipment physically isolated. Do not upload firmware or retry writes blindly.")
        else:
            print("A retained restore binding requires configuration recovery. "
                  "Keep equipment physically isolated. Use only an explicit, "
                  "independently authorized recovery operation; "
                  "do not upload firmware or retry writes blindly.")
    print("Read-only boot status; not authentication, proof of physical safety, or authorization to restore.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
