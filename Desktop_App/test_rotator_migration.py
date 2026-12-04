import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import unittest
from unittest import mock
import zlib

import rotator_backup
import rotator_migration


ROOT = Path(__file__).resolve().parent.parent


class FakeSocket:
    def __init__(self, result="IMPORTED", fail=False, fail_ack=False):
        self.result = result
        self.fail = fail
        self.fail_ack = fail_ack
        self.requests = []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def connect(self, address):
        self.address = address

    def settimeout(self, timeout):
        self.timeout = timeout

    def send(self, request):
        self.requests.append(request)
        return len(request)

    def recv(self, _):
        if self.requests[-1].startswith(b"RFPM_MAINT_ACK_V1,"):
            if self.fail_ack:
                raise TimeoutError("lost confirmation")
            return self.requests[-1] + b",ACCEPTED"
        if self.fail:
            raise TimeoutError("lost reply")
        _, nonce, hardware_id, _ = self.requests[0].decode("ascii").split(",")
        body = f"{rotator_migration.PROTOCOL},{nonce},{hardware_id},{self.result}"
        return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")


class RotatorMigrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which("g++"):
            raise unittest.SkipTest("g++ is required for the firmware migration protocol test")
        cls.temp = tempfile.TemporaryDirectory()
        exe = Path(cls.temp.name) / ("migration.exe" if os.name == "nt" else "migration")
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(sketch), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                        str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_migration.cpp"),
                        "-o", str(exe)], check=True)
        cls.packet = subprocess.check_output([str(exe)]).strip()

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.original = Path(self.tempdir.name) / "original.json"
        self.current = Path(self.tempdir.name) / "current.json"
        image = b"G\xff" + struct.pack("<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -15)
        self.snapshot = {"device": "rotator", "layout": "rotator-v1",
                         "firmware": "3.1.0-recovery-dev1", "hardware_id": "04e9e5010203",
                         "eeprom_offset": 0, "eeprom_hex": image.hex()}
        rotator_backup.write_backup(self.original, self.snapshot)
        rotator_backup.write_backup(self.current, self.snapshot)

    def run_migration(self, host, port, original, current, *, confirmed, saved_snapshot=None):
        return rotator_migration.migrate(
            host, port, original, current, confirmed=confirmed, original_snapshot=self.snapshot,
            saved_snapshot=self.snapshot if saved_snapshot is None else saved_snapshot)

    def test_firmware_response_checksum_and_nonce(self):
        self.assertEqual(rotator_migration.parse_response(
            self.packet, "0123456789abcdef", "04e9e5010203"), "IMPORTED_ACK")
        with self.assertRaises(ValueError):
            rotator_migration.parse_response(self.packet, "fedcba9876543210", "04e9e5010203")
        with self.assertRaisesRegex(ValueError, "checksum"):
            rotator_migration.parse_response(self.packet[:-1] + b"z", "0123456789abcdef", "04e9e5010203")

    def test_migration_sends_once_and_requires_active_verification(self):
        sock = FakeSocket()
        with (mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot),
              mock.patch.object(rotator_migration.socket, "socket", return_value=sock),
              mock.patch.object(rotator_backup, "verify_active_configuration", return_value=self.snapshot) as verify):
            result = self.run_migration("192.0.2.2", 7946, self.original, self.current, confirmed=True)
        self.assertEqual(result, self.snapshot)
        self.assertEqual(len(sock.requests), 1)
        self.assertTrue(sock.requests[0].endswith(self.snapshot["eeprom_hex"].encode("ascii")))
        verify.assert_called_once_with("192.0.2.2", 7946, self.snapshot)

    def test_new_migration_acknowledges_response(self):
        sock = FakeSocket("IMPORTED_ACK")
        with (mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot),
              mock.patch.object(rotator_migration.socket, "socket", return_value=sock),
              mock.patch.object(rotator_backup, "verify_active_configuration", return_value=self.snapshot)):
            self.run_migration("host", 7946, self.original, self.current, confirmed=True)
        nonce = sock.requests[0].decode("ascii").split(",")[1]
        self.assertEqual(sock.requests[1], f"RFPM_MAINT_ACK_V1,{nonce}".encode("ascii"))

    def test_missing_ack_confirmation_is_unknown_without_retry(self):
        sock = FakeSocket("IMPORTED_ACK", fail_ack=True)
        with (mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot),
              mock.patch.object(rotator_migration.socket, "socket", return_value=sock),
              mock.patch.object(rotator_backup, "verify_active_configuration", return_value=self.snapshot) as verify):
            with self.assertRaisesRegex(rotator_migration.MigrationOutcomeUnknown,
                                        "acknowledgement was not confirmed.*requested image"):
                self.run_migration("host", 7946, self.original, self.current, confirmed=True)
        self.assertEqual(len(sock.requests), 2)
        verify.assert_called_once_with("host", 7946, self.snapshot, timeout=30)

    def test_already_configured_is_not_accepted_without_verification(self):
        with (mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot),
              mock.patch.object(rotator_migration.socket, "socket", return_value=FakeSocket("ALREADY")),
              mock.patch.object(rotator_backup, "verify_active_configuration",
                                side_effect=ValueError("active image differs")) as verify):
            with self.assertRaises(rotator_migration.MigrationOutcomeUnknown):
                self.run_migration("host", 7946, self.original, self.current, confirmed=True)
            verify.assert_called_once()

    def test_no_write_without_confirmation_or_matching_backup_and_live_image(self):
        with (mock.patch.object(rotator_migration.socket, "socket") as socket_factory,
              mock.patch.object(rotator_backup, "read_legacy_rotator") as read):
            with self.assertRaisesRegex(ValueError, "confirmation"):
                self.run_migration("host", 7946, self.original, self.current, confirmed=False)
            read.assert_not_called()
            changed = dict(self.snapshot, eeprom_hex="47fe" + self.snapshot["eeprom_hex"][4:])
            read.return_value = changed
            with self.assertRaisesRegex(ValueError, "no longer match"):
                self.run_migration("host", 7946, self.original, self.current, confirmed=True)
            socket_factory.assert_not_called()
            rotator_backup.write_backup(Path(self.tempdir.name) / "different.json", changed)
            with self.assertRaisesRegex(ValueError, "Saved backups do not match"):
                self.run_migration("host", 7946, self.original,
                                   Path(self.tempdir.name) / "different.json", confirmed=True,
                                   saved_snapshot=changed)
            socket_factory.assert_not_called()

    def test_timeout_unknown_never_retries(self):
        sock = FakeSocket(fail=True)
        with (mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot),
              mock.patch.object(rotator_migration.socket, "socket", return_value=sock),
              mock.patch.object(rotator_backup, "verify_active_configuration",
                                side_effect=TimeoutError("unavailable")) as verify):
            with self.assertRaisesRegex(rotator_migration.MigrationOutcomeUnknown,
                                        "outcome unknown.*reply not received.*could not confirm"):
                self.run_migration("host", 7946, self.original, self.current, confirmed=True)
            self.assertEqual(len(sock.requests), 1)
            verify.assert_called_once_with("host", 7946, self.snapshot, timeout=30)

    def test_confirmed_backups_cannot_be_replaced_before_migration(self):
        changed = dict(self.snapshot, eeprom_hex="47fe" + self.snapshot["eeprom_hex"][4:])
        for path in (self.original, self.current):
            path.write_text(json.dumps(rotator_backup.make_backup(changed)), encoding="utf-8")
        with (mock.patch.object(rotator_backup, "read_legacy_rotator") as read,
              mock.patch.object(rotator_migration.socket, "socket") as socket_factory):
            with self.assertRaisesRegex(ValueError, "changed after confirmation"):
                self.run_migration("host", 7946, self.original, self.current, confirmed=True)
            read.assert_not_called()
            socket_factory.assert_not_called()

    def test_udp_migration_from_backup_through_active_snapshot(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        port = server.getsockname()[1]
        requests, errors = [], []

        def respond():
            try:
                for protocol in ("RFPM_RECOVERY_V1", "RFPM_LEGACY_V1", "RFPM_RECOVERY_V1",
                                 "RFPM_MIGRATE_V1", "RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1"):
                    data, caller = server.recvfrom(512)
                    fields = data.decode("ascii").strip().split(",")
                    requests.append(fields)
                    if fields[0] != protocol:
                        raise ValueError(f"Unexpected protocol {fields[0]}")
                    if protocol == "RFPM_RECOVERY_V1":
                        state = "READY" if len(requests) > 4 else "BLANK"
                        body = f"{protocol},{fields[1]},rotator-v1,{self.snapshot['hardware_id']},{state}"
                    elif protocol == "RFPM_MIGRATE_V1":
                        if fields[2:] != [self.snapshot["hardware_id"], self.snapshot["eeprom_hex"]]:
                            raise ValueError("Unexpected migration candidate")
                        body = f"{protocol},{fields[1]},{self.snapshot['hardware_id']},IMPORTED"
                    else:
                        body = (f"{protocol},{fields[1]},rotator-v1,{self.snapshot['firmware']},"
                                f"{self.snapshot['hardware_id']},{self.snapshot['eeprom_hex']}")
                    server.sendto(f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii"), caller)
            except (OSError, ValueError) as error:
                errors.append(error)
            finally:
                server.close()

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            result = self.run_migration("127.0.0.1", port, self.original, self.current, confirmed=True)
        finally:
            thread.join(timeout=5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(requests), 6)
        self.assertEqual(result, self.snapshot)

    def test_device_rejection_and_uncertain_verification(self):
        with mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=self.snapshot):
            for result, exception in (("MISMATCH", ValueError), ("BLOCKED", ValueError),
                                      ("UNKNOWN", rotator_migration.MigrationOutcomeUnknown),
                                      ("UNAVAILABLE", rotator_migration.MigrationOutcomeUnknown)):
                with self.subTest(result=result), \
                     mock.patch.object(rotator_migration.socket, "socket", return_value=FakeSocket(result)):
                    with self.assertRaises(exception):
                        self.run_migration("host", 7946, self.original, self.current, confirmed=True)
            with (mock.patch.object(rotator_migration.socket, "socket", return_value=FakeSocket()),
                  mock.patch.object(rotator_backup, "verify_active_configuration", side_effect=TimeoutError("reboot"))):
                with self.assertRaises(rotator_migration.MigrationOutcomeUnknown):
                    self.run_migration("host", 7946, self.original, self.current, confirmed=True)

    def test_post_reboot_requires_matching_identity_and_bytes(self):
        status = {"layout": "rotator-v1", "hardware_id": self.snapshot["hardware_id"], "state": "READY"}
        with (mock.patch.object(rotator_backup.recovery_status, "read_status", return_value=status),
              mock.patch.object(rotator_backup, "read_rotator", return_value=self.snapshot)):
            self.assertEqual(rotator_backup.verify_active_configuration("host", 7946, self.snapshot), self.snapshot)
        for bad in (dict(self.snapshot, hardware_id="000000000000"),
                    dict(self.snapshot, eeprom_hex="47fe" + self.snapshot["eeprom_hex"][4:])):
            with self.subTest(bad=bad), \
                 mock.patch.object(rotator_backup.recovery_status, "read_status", return_value=status), \
                 mock.patch.object(rotator_backup, "read_rotator", return_value=bad):
                with self.assertRaisesRegex(ValueError, "does not match"):
                    rotator_backup.verify_active_configuration("host", 7946, self.snapshot)
        with self.assertRaises(TimeoutError):
            rotator_backup.verify_active_configuration("host", 7946, self.snapshot, timeout=0)


if __name__ == "__main__":
    unittest.main()
