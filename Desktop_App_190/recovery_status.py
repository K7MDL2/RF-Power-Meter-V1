"""Read-only status client for experimental recovery-interlock firmware."""

import argparse
import hmac
import re
import secrets
import socket
import sys
import time
import zlib

PROTOCOL = "RFPM_RECOVERY_V1"
STATES = {"UNAVAILABLE", "BLANK", "UNPROVISIONED", "PENDING", "ERROR", "INVALID_IMAGE", "READY"}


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
                result = parse_response(packet, nonce, device)
                if result is not None:
                    return result
    raise TimeoutError("Recovery status unavailable; experimental interlock firmware is required")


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
    print("Read-only boot status; not authentication, proof of physical safety, or authorization to restore.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
