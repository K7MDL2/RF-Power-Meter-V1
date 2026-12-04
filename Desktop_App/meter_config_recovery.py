"""Experimental explicit UDP recovery for interrupted or invalid meter configuration files."""

import re
import secrets
import socket
import time

import meter_file_backup
import recovery_status


PROTOCOL = "RFPM_CONFIG_RECOVERY_V1"
ALLOWED = {"CAPABLE", "RESOLVED", "RESOLVED_ACK", "RECOVERED", "RECOVERED_ACK", "UNCHANGED",
           "RECOVERY_REQUIRED", "INVALID", "WRONG_DEVICE", "INTERLOCK", "UNKNOWN"}


class RecoveryOutcomeUnknown(OSError):
    """The meter may have changed storage; do not retry blindly."""


def _uncertain_recovery(host, port, hardware_id, reason):
    try:
        actual = _verify_recovery(host, port, hardware_id, timeout=30)
    except RecoveryOutcomeUnknown as error:
        detail = f"Read-only verification could not confirm READY: {error}"
    else:
        detail = (f"Read-only verification found the matching meter READY; "
                  f"this does not prove which operation wrote it (firmware {actual['firmware']}).")
    return RecoveryOutcomeUnknown(f"Recovery outcome unknown: {reason}. {detail} Do not retry blindly.")


def parse_response(packet, nonce, hardware_id):
    return meter_file_backup.parse_maintenance_response(
        packet, PROTOCOL, nonce, hardware_id, ALLOWED)


def recover(host, port, operation, *, confirmed):
    if confirmed is not True:
        raise ValueError("Explicit recovery confirmation is required")
    if operation not in ("KEEP_NEW", "KEEP_OLD") and not re.fullmatch(r"REPAIR_V[1-5]", operation):
        raise ValueError("Invalid recovery operation")

    try:
        status = recovery_status.read_status("meter", host, port)
    except (OSError, ValueError) as error:
        raise ValueError(f"Recovery preflight failed; no recovery write was sent: {error}") from error
    if status["state"] not in ("RECOVERY_REQUIRED", "INVALID_IMAGE"):
        raise ValueError(f"Meter does not require manual recovery: {status['state']}; "
                         "no recovery write was sent")
    hardware_id = status["hardware_id"]

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(3)
        nonce = secrets.token_hex(8)
        probe = f"{PROTOCOL},{nonce},CAP\n".encode("ascii")
        if sock.send(probe) != len(probe):
            raise OSError("Short recovery capability request write")
        try:
            result = parse_response(sock.recv(512), nonce, hardware_id)
        except (OSError, ValueError) as error:
            raise ValueError(f"Recovery capability check failed; no recovery write was sent: {error}") from error
        if result != "CAPABLE":
            raise ValueError(f"Recovery capability rejected: {result}; no recovery write was sent")

        nonce = secrets.token_hex(8)
        request = f"{PROTOCOL},{nonce},{hardware_id},{operation}\n".encode("ascii")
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
                meter_file_backup.send_maintenance_ack(sock, nonce)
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
    last_error = "meter did not become ready"
    while time.monotonic() < deadline:
        try:
            status = recovery_status.read_status("meter", host, port)
            if status["hardware_id"] != hardware_id:
                raise ValueError("Meter identity changed during recovery")
            if status["state"] == "READY":
                actual = meter_file_backup.read_meter_file(host, port)
                if actual["hardware_id"] != hardware_id:
                    raise ValueError("Snapshot meter identity changed during recovery verification")
                return actual
            if status["state"] not in ("PENDING", "RECOVERY_REQUIRED", "INVALID_IMAGE", "UNAVAILABLE"):
                raise ValueError(f"Meter entered {status['state']} during recovery")
            last_error = f"meter reports {status['state']}"
        except OSError as error:
            last_error = str(error)
        except ValueError as error:
            raise RecoveryOutcomeUnknown(f"Recovery write was sent; verification failed: {error}") from error
        time.sleep(min(0.25, max(0, deadline - time.monotonic())))
    raise RecoveryOutcomeUnknown(f"Could not verify recovery: {last_error}")
