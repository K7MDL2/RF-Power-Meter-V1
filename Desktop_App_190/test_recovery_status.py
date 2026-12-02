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
