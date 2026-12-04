"""Experimental explicit UDP recovery for interrupted or invalid rotator files."""

import hmac
import re
import secrets
import socket
import time
import zlib

import recovery_status
import rotator_backup


PROTOCOL = "RFPM_CONFIG_RECOVERY_V1"
ALLOWED = {"CAPABLE", "RESOLVED", "RESOLVED_ACK", "RECOVERED", "RECOVERED_ACK", "UNCHANGED",
           "RECOVERY_REQUIRED", "INVALID", "WRONG_DEVICE", "INTERLOCK", "UNKNOWN"}


class RecoveryOutcomeUnknown(OSError):
    """The controller may have changed storage; do not retry blindly."""


def _uncertain_recovery(host, port, hardware_id, reason):
    try:
        actual = _verify_recovery(host, port, hardware_id, timeout=30)
    except RecoveryOutcomeUnknown as error:
        detail = f"Read-only verification could not confirm READY: {error}"
    else:
        detail = (f"Read-only verification found the matching device READY with active image "
                  f"{actual['eeprom_hex']}; this does not prove which operation wrote it.")
    return RecoveryOutcomeUnknown(f"Recovery outcome unknown: {reason}. {detail} Do not retry blindly.")


def parse_response(packet, nonce, hardware_id):
    try:
        text = packet.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("Recovery response is not ASCII") from error
    fields = text.split(",")
    if len(fields) != 5 or fields[0] != PROTOCOL or fields[1] != nonce:
        raise ValueError("Unexpected recovery response")
    if not re.fullmatch(r"[0-9a-f]{12}", fields[2]):
        raise ValueError("Invalid recovery hardware identifier")
    if fields[2] != hardware_id:
        raise ValueError("Recovery response is for a different device")
    if fields[3] not in ALLOWED:
        raise ValueError("Unrecognized recovery response")
    if not re.fullmatch(r"[0-9a-f]{8}", fields[4]):
        raise ValueError("Invalid recovery response checksum")
    expected = f"{zlib.crc32(text.rsplit(',', 1)[0].encode('ascii')):08x}"
    if not hmac.compare_digest(fields[4], expected):
        raise ValueError("Recovery response checksum mismatch")
    return fields[3]


def recover(host, port, operation, *, confirmed):
    if confirmed is not True:
        raise ValueError("Explicit recovery confirmation is required")
    if operation not in ("KEEP_NEW", "KEEP_OLD") and not re.fullmatch(r"REPAIR_V[1-5]", operation):
        raise ValueError("Invalid recovery operation")

    try:
        status = recovery_status.read_status("rotator", host, port)
    except (OSError, ValueError) as error:
        raise ValueError(f"Recovery preflight failed; no recovery write was sent: {error}") from error
    if status["state"] not in ("RECOVERY_REQUIRED", "INVALID_IMAGE"):
        raise ValueError(f"Rotator does not require manual recovery: {status['state']}; "
                         "no recovery write was sent")
    hardware_id = status["hardware_id"]

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(3)
        nonce = secrets.token_hex(8)
        probe = f"{PROTOCOL},{nonce},CAP".encode("ascii")
        if sock.send(probe) != len(probe):
            raise OSError("Short recovery capability request write")
        try:
            result = parse_response(sock.recv(512), nonce, hardware_id)
        except (OSError, ValueError) as error:
            raise ValueError(f"Recovery capability check failed; no recovery write was sent: {error}") from error
        if result != "CAPABLE":
            raise ValueError(f"Recovery capability rejected: {result}; no recovery write was sent")

        nonce = secrets.token_hex(8)
        request = f"{PROTOCOL},{nonce},{hardware_id},{operation}".encode("ascii")
        try:
            if sock.send(request) != len(request):
                raise OSError("Short recovery request write")
        except OSError as error:
            raise RecoveryOutcomeUnknown(f"Recovery outcome unknown: {error}") from error
        try:
            result = parse_response(sock.recv(512), nonce, hardware_id)
        except TimeoutError as error:
            raise _uncertain_recovery(host, port, hardware_id,
                                      f"recovery reply not received: {error}") from error
        except (OSError, ValueError) as error:
            raise RecoveryOutcomeUnknown(f"Recovery outcome unknown: {error}") from error
        if result in ("RESOLVED_ACK", "RECOVERED_ACK"):
            try:
                rotator_backup.send_maintenance_ack(sock, nonce)
            except (OSError, ValueError) as error:
                raise _uncertain_recovery(host, port, hardware_id,
                                          f"reply acknowledgement was not confirmed: {error}") from error

    if result not in ("RESOLVED", "RESOLVED_ACK", "RECOVERED", "RECOVERED_ACK", "UNCHANGED"):
        if result in ("UNKNOWN", "INTERLOCK", "RECOVERY_REQUIRED"):
            raise RecoveryOutcomeUnknown(f"Recovery outcome unknown or blocked: {result}")
        raise ValueError(f"Recovery rejected: {result}")

    return _verify_recovery(host, port, hardware_id)


def _verify_recovery(host, port, hardware_id, timeout=15):
    deadline = time.monotonic() + timeout
    last_error = "controller did not become ready"
    while time.monotonic() < deadline:
        try:
            status = recovery_status.read_status("rotator", host, port)
            if status["hardware_id"] != hardware_id:
                raise ValueError("Device identity changed during recovery")
            if status["state"] == "READY":
                actual = rotator_backup.read_rotator(host, port)
                if actual["hardware_id"] != hardware_id:
                    raise ValueError("Snapshot device identity changed during recovery verification")
                return actual
            if status["state"] not in ("PENDING", "RECOVERY_REQUIRED", "INVALID_IMAGE", "UNAVAILABLE"):
                raise ValueError(f"Device entered {status['state']} during recovery")
            last_error = f"device reports {status['state']}"
        except OSError as error:
            last_error = str(error)
        except ValueError as error:
            raise RecoveryOutcomeUnknown(f"Recovery write was sent; verification failed: {error}") from error
        time.sleep(min(0.25, max(0, deadline - time.monotonic())))
    raise RecoveryOutcomeUnknown(f"Could not verify recovery: {last_error}")
