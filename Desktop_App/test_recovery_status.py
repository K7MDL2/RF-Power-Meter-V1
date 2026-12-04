import contextlib
import io
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import threading
import unittest
from unittest import mock
import zlib

import recovery_status


def packet(body):
    return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")


class FakeUSBPort:
    def __init__(self, response=b""):
        self.is_open = True
        self.timeout = 0
        self.write_timeout = 0.001
        self.response = response
        self.requests = []
        self.rts = False
        self.dtr = False

    def write(self, data):
        self.requests.append(data)
        return len(data)

    def read(self, size):
        result, self.response = self.response[:size], self.response[size:]
        return result


class RecoveryStatusTests(unittest.TestCase):
    def test_parser_validates_identity_state_and_checksum(self):
        nonce = "0123456789abcdef"
        body = f"RFPM_RECOVERY_V1,{nonce},meter-v1,04e9e50d632c,PENDING"
        self.assertEqual(recovery_status.parse_response(packet(body), nonce, "meter"), {
            "layout": "meter-v1", "hardware_id": "04e9e50d632c", "state": "PENDING",
        })
        self.assertIsNone(recovery_status.parse_response(packet(body), "aaaaaaaaaaaaaaaa", "meter"))
        with self.assertRaisesRegex(ValueError, "checksum"):
            recovery_status.parse_response(packet(body)[:-8] + b"00000000", nonce, "meter")
        for invalid in (
            body.replace("meter-v1", "rotator-v1"),
            body.replace("04e9e50d632c", "invalid"),
            body.replace("PENDING", "UNKNOWN"),
            body + ",extra",
        ):
            with self.subTest(body=invalid), self.assertRaises(ValueError):
                recovery_status.parse_response(packet(invalid), nonce, "meter")
        with self.assertRaisesRegex(ValueError, "rejected"):
            recovery_status.parse_response(packet("RFPM_RECOVERY_V1,ERROR"), nonce, "meter")
        with self.assertRaisesRegex(ValueError, "ASCII"):
            recovery_status.parse_response(b"\xff", nonce, "meter")

    def test_local_udp_response_does_not_accept_stale_nonce(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        errors = []

        def respond():
            try:
                request, caller = server.recvfrom(128)
                protocol, nonce = request.decode("ascii").strip().split(",")
                if protocol != "RFPM_RECOVERY_V1":
                    raise ValueError("Unexpected status request")
                stale = "0" * 16 if nonce != "0" * 16 else "1" * 16
                server.sendto(packet(f"{protocol},{stale},rotator-v1,001122334455,READY"), caller)
                server.sendto(packet(f"{protocol},{nonce},rotator-v1,001122334455,PENDING"), caller)
            except (OSError, ValueError) as error:
                errors.append(error)

        worker = threading.Thread(target=respond)
        worker.start()
        try:
            result = recovery_status.read_status("rotator", "127.0.0.1", server.getsockname()[1])
        finally:
            worker.join(timeout=5)
            server.close()
        self.assertFalse(worker.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(result["state"], "PENDING")
        self.assertEqual(result["hardware_id"], "001122334455")

    def test_udp_reports_rotator_busy_or_invalid_response_with_target(self):
        for reply, message in ((b"RTR1-BUSY", "RTR1-BUSY"),
                               (b"unrelated", "Invalid recovery status response")):
            with self.subTest(reply=reply):
                sock = mock.MagicMock()
                sock.__enter__.return_value = sock
                sock.recv.return_value = reply
                with mock.patch.object(recovery_status.socket, "socket", return_value=sock):
                    with self.assertRaisesRegex(ValueError, message) as error:
                        recovery_status.read_status("rotator", "192.0.2.2", 7946)
                self.assertIn("192.0.2.2:7946", str(error.exception))
                self.assertIn("firmware", str(error.exception))

    def test_cli_reports_failure_and_does_not_claim_safety(self):
        with mock.patch.object(recovery_status, "read_status", side_effect=TimeoutError("timeout")):
            with contextlib.redirect_stderr(io.StringIO()) as errors:
                self.assertEqual(recovery_status.main(["meter", "127.0.0.1"]), 1)
            self.assertIn("timeout", errors.getvalue())
        with mock.patch.object(recovery_status, "read_status", return_value={
            "layout": "meter-v1", "hardware_id": "001122334455", "state": "READY",
        }):
            with contextlib.redirect_stdout(io.StringIO()) as output, contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(recovery_status.main(["meter", "127.0.0.1"]), 0)
            self.assertIn("not authentication", output.getvalue())
            self.assertIn("Boot status: READY", output.getvalue())

    def test_cli_explains_retained_binding_without_offering_restore(self):
        with mock.patch.object(recovery_status, "read_status", return_value={
            "layout": "meter-v1", "hardware_id": "001122334455", "state": "RECOVERY_REQUIRED",
        }):
            with contextlib.redirect_stdout(io.StringIO()) as output, contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(recovery_status.main(["meter", "127.0.0.1"]), 0)
        self.assertIn("RECOVERY_REQUIRED", output.getvalue())
        self.assertIn("retained restore binding", output.getvalue())
        self.assertIn("not available", output.getvalue())
        self.assertIn("Do not upload", output.getvalue())

    def test_usb_status_correlates_reply_without_changing_port(self):
        nonce = "0123456789abcdef"
        stale = packet("RFPM_RECOVERY_V1,ffffffffffffffff,meter-v1,001122334455,READY")
        current = packet(f"RFPM_RECOVERY_V1,{nonce},meter-v1,001122334455,PENDING")
        port = FakeUSBPort(stale + b"\n" + current + b"\n")
        with mock.patch.object(recovery_status.secrets, "token_hex", return_value=nonce):
            result = recovery_status.read_usb_status("meter", port, timeout=0.5)
        self.assertEqual(result["state"], "PENDING")
        self.assertEqual(port.requests, [f"RFPM_RECOVERY_V1,{nonce}\n".encode("ascii")])
        self.assertFalse(port.rts)
        self.assertFalse(port.dtr)
        self.assertTrue(port.is_open)
        self.assertEqual(port.timeout, 0)
        self.assertEqual(port.write_timeout, 0.001)

    def test_usb_status_rejects_unsafe_port_and_invalid_response(self):
        for field, value in (("is_open", False), ("timeout", None), ("timeout", 0.1),
                             ("write_timeout", None), ("write_timeout", 0), ("write_timeout", 3)):
            with self.subTest(field=field, value=value):
                port = FakeUSBPort()
                setattr(port, field, value)
                with self.assertRaisesRegex(ValueError, "serial port"):
                    recovery_status.read_usb_status("meter", port)
                self.assertEqual(port.requests, [])
        for response, error in ((b"x" * 127 + b"\n", "oversized"),
                                (b"\x00\n", "Invalid"), (b"not a response\n", "Invalid")):
            with self.subTest(response=response):
                port = FakeUSBPort(response)
                with self.assertRaisesRegex(ValueError, error):
                    recovery_status.read_usb_status("meter", port)
        port = FakeUSBPort()
        port.write = mock.Mock(return_value=1)
        with self.assertRaisesRegex(OSError, "Short"):
            recovery_status.read_usb_status("meter", port)
        with self.assertRaises(TimeoutError):
            recovery_status.read_usb_status("meter", FakeUSBPort(), timeout=0.01)

    def test_usb_status_rejects_response_completed_at_deadline(self):
        nonce = "0123456789abcdef"
        response = packet(f"RFPM_RECOVERY_V1,{nonce},meter-v1,001122334455,READY") + b"\n"
        for completion in (0.999, 1.0, 1.001):
            with self.subTest(completion=completion):
                port = FakeUSBPort(response)
                clock = [0.0]
                read = port.read

                def delayed_newline(size):
                    byte = read(size)
                    if byte == b"\n":
                        clock[0] = completion
                    return byte

                port.read = delayed_newline
                with mock.patch.object(recovery_status.secrets, "token_hex", return_value=nonce), \
                     mock.patch.object(recovery_status.time, "monotonic", side_effect=lambda: clock[0]):
                    if completion < 1.0:
                        self.assertEqual(recovery_status.read_usb_status("meter", port, timeout=1.0)["state"],
                                         "READY")
                    else:
                        with self.assertRaises(TimeoutError):
                            recovery_status.read_usb_status("meter", port, timeout=1.0)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the firmware status bridge")
    def test_local_udp_interoperates_with_firmware_encoder(self):
        root = Path(__file__).resolve().parent.parent
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("status.exe" if os.name == "nt" else "status")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(root / "RFPM_Recovery" / "src"),
                 str(root / "RFPM_Recovery" / "tests" / "recovery_status_bridge.cpp"),
                 "-o", str(exe)], check=True,
            )
            server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            server.bind(("127.0.0.1", 0))
            server.settimeout(4)
            errors = []

            def respond():
                try:
                    request, caller = server.recvfrom(128)
                    result = subprocess.run([str(exe)], input=request, capture_output=True, check=True)
                    server.sendto(result.stdout.strip(), caller)
                except (OSError, subprocess.SubprocessError) as error:
                    errors.append(error)

            worker = threading.Thread(target=respond)
            worker.start()
            try:
                status = recovery_status.read_status("rotator", "127.0.0.1", server.getsockname()[1])
            finally:
                worker.join(timeout=5)
                server.close()
            self.assertFalse(worker.is_alive())
            self.assertEqual(errors, [])
            self.assertEqual(status, {
                "layout": "rotator-v1", "hardware_id": "001122334455", "state": "PENDING",
            })


if __name__ == "__main__":
    unittest.main()
