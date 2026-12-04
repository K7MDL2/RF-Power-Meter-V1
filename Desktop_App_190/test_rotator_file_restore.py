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
import rotator_config_editor
import rotator_file_restore


ROOT = Path(__file__).resolve().parent.parent


class FakeSocket:
    def __init__(self, result="RESTORED", fail=False, fail_probe=False, fail_ack=False):
        self.result = result
        self.fail = fail
        self.fail_probe = fail_probe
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
        fields = self.requests[-1].decode("ascii").split(",")
        if fields[0] == "RFPM_MAINT_ACK_V1":
            if self.fail_ack:
                raise TimeoutError("lost acknowledgement confirmation")
            return self.requests[-1] + b",ACCEPTED"
        if fields[-1] == "CAP":
            if self.fail_probe:
                raise TimeoutError("capability unavailable")
            body = f"{rotator_file_restore.PROTOCOL},{fields[1]},04e9e5010203,CAPABLE"
            return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")
        if self.fail:
            raise TimeoutError("lost reply")
        _, nonce, hardware_id, _, _ = fields
        body = f"{rotator_file_restore.PROTOCOL},{nonce},{hardware_id},{self.result}"
        return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")


class RotatorFileRestoreTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which("g++"):
            raise unittest.SkipTest("g++ is required for the firmware restore protocol test")
        cls.temp = tempfile.TemporaryDirectory()
        exe = Path(cls.temp.name) / ("restore.exe" if os.name == "nt" else "restore")
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(sketch), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                        str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_file_restore.cpp"),
                        "-o", str(exe)], check=True)
        cls.packet = subprocess.check_output([str(exe)]).strip()

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.candidate_path = Path(self.tempdir.name) / "candidate.json"
        self.before_path = Path(self.tempdir.name) / "before.json"
        image = b"G\xff" + struct.pack("<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -15)
        self.before = {"device": "rotator", "layout": "rotator-v1",
                       "firmware": "3.1.0-recovery-dev1", "hardware_id": "04e9e5010203",
                       "eeprom_offset": 0, "eeprom_hex": image.hex()}
        self.candidate = dict(self.before, eeprom_hex=(image[:-2] + struct.pack("<h", -14)).hex())
        rotator_backup.write_backup(self.candidate_path, self.candidate)

    def save_before(self):
        rotator_backup.write_backup(self.before_path, self.before)

    def run_restore(self, host, port, *, confirmed, history_version=None):
        return rotator_file_restore.restore(
            host, port, self.candidate_path, self.before_path, confirmed=confirmed,
            candidate_snapshot=self.candidate, before_snapshot=self.before, history_version=history_version)

    def test_firmware_packet_has_verified_checksum(self):
        result = rotator_backup.parse_maintenance_response(
            self.packet, rotator_file_restore.PROTOCOL, "0123456789abcdef",
            self.before["hardware_id"], {"RESTORED_ACK"})
        self.assertEqual(result, "RESTORED_ACK")
        with self.assertRaises(ValueError):
            rotator_backup.parse_maintenance_response(
                self.packet, rotator_file_restore.PROTOCOL, "fedcba9876543210",
                self.before["hardware_id"], {"RESTORED"})

    def test_preflight_saves_before_image_only_for_matching_target(self):
        with mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before):
            candidate, current = rotator_file_restore.prepare("host", 7946, self.candidate_path, self.before_path)
            self.assertEqual((candidate, current), (self.candidate, self.before))
            self.assertEqual(rotator_backup.read_backup(self.before_path)["snapshot"], self.before)
            saved = self.before_path.read_bytes()
            with self.assertRaises(FileExistsError):
                rotator_file_restore.prepare("host", 7946, self.candidate_path, self.before_path)
            self.assertEqual(self.before_path.read_bytes(), saved)
        other = dict(self.before, hardware_id="000000000000")
        path = Path(self.tempdir.name) / "mismatch.json"
        with mock.patch.object(rotator_backup, "read_ready_rotator", return_value=other):
            with self.assertRaisesRegex(ValueError, "hardware ID"):
                rotator_file_restore.prepare("host", 7946, self.candidate_path, path)
        self.assertFalse(path.exists())

    def test_ready_capture_requires_stable_state_and_identity(self):
        state = {"layout": "rotator-v1", "hardware_id": self.before["hardware_id"], "state": "READY"}
        with (mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, state]),
              mock.patch.object(rotator_backup, "read_rotator", return_value=self.before)):
            self.assertEqual(rotator_backup.read_ready_rotator("host"), self.before)
        with (mock.patch.object(rotator_backup.recovery_status, "read_status",
                                return_value=dict(state, state="RECOVERY_REQUIRED")),
              mock.patch.object(rotator_backup, "read_rotator") as read):
            with self.assertRaisesRegex(ValueError, "not ready"):
                rotator_backup.read_ready_rotator("host")
            read.assert_not_called()
        for after in (dict(state, state="ERROR"), dict(state, hardware_id="000000000000")):
            with self.subTest(after=after), \
                 mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, after]), \
                 mock.patch.object(rotator_backup, "read_rotator", return_value=self.before):
                with self.assertRaisesRegex(ValueError, "changed"):
                    rotator_backup.read_ready_rotator("host")

    def test_history_capture_checks_version_state_and_identity(self):
        state = {"layout": "rotator-v1", "hardware_id": self.before["hardware_id"], "state": "READY"}
        with (mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, state]),
              mock.patch.object(rotator_backup, "_read_snapshot", return_value=self.candidate) as read):
            self.assertEqual(rotator_backup.read_history_rotator("host", 7946, 3), self.candidate)
            read.assert_called_once_with("host", 7946, rotator_backup.HISTORY_PROTOCOL, 3)
        for version in (0, 6, True, "1"):
            with self.subTest(version=version), self.assertRaisesRegex(ValueError, "between 1 and 5"):
                rotator_backup.read_history_rotator("host", 7946, version)
        with (mock.patch.object(rotator_backup.recovery_status, "read_status",
                                side_effect=[state, dict(state, state="ERROR")]),
              mock.patch.object(rotator_backup, "_read_snapshot", return_value=self.candidate)):
            with self.assertRaisesRegex(ValueError, "changed"):
                rotator_backup.read_history_rotator("host", 7946, 1)
        with (mock.patch.object(rotator_backup.recovery_status, "read_status", return_value=state),
              mock.patch.object(rotator_backup, "_read_snapshot",
                                return_value=dict(self.candidate, hardware_id="000000000000"))):
            with self.assertRaisesRegex(ValueError, "identity"):
                rotator_backup.read_history_rotator("host", 7946, 1)

    def test_history_prepare_saves_selected_and_before_images(self):
        candidate_path = Path(self.tempdir.name) / "history.json"
        with (mock.patch.object(rotator_backup, "read_ready_rotator", side_effect=[self.before, self.before]),
              mock.patch.object(rotator_backup, "read_history_rotator", return_value=self.candidate) as read):
            candidate, before = rotator_file_restore.prepare_history(
                "host", 7946, 4, candidate_path, self.before_path)
        read.assert_called_once_with("host", 7946, 4)
        self.assertEqual((candidate, before), (self.candidate, self.before))
        self.assertEqual(rotator_backup.read_backup(candidate_path)["snapshot"], self.candidate)
        self.assertEqual(rotator_backup.read_backup(self.before_path)["snapshot"], self.before)
        other_path = Path(self.tempdir.name) / "other.json"
        with (mock.patch.object(rotator_backup, "read_ready_rotator", side_effect=[self.before, self.candidate]),
              mock.patch.object(rotator_backup, "read_history_rotator", return_value=self.candidate)):
            with self.assertRaisesRegex(ValueError, "changed during history"):
                rotator_file_restore.prepare_history("host", 7946, 1, other_path, self.before_path)
        self.assertFalse(other_path.exists())

    def test_changed_confirmed_backup_or_history_never_sends_restore(self):
        self.save_before()
        replaced = dict(self.candidate, eeprom_hex=self.before["eeprom_hex"])
        self.candidate_path.write_text(json.dumps(rotator_backup.make_backup(replaced)), encoding="utf-8")
        with (mock.patch.object(rotator_backup, "read_ready_rotator") as read,
              mock.patch.object(rotator_file_restore.socket, "socket") as socket_factory):
            with self.assertRaisesRegex(ValueError, "changed after confirmation"):
                self.run_restore("host", 7946, confirmed=True)
            read.assert_not_called()
            socket_factory.assert_not_called()
        self.candidate_path.write_text(json.dumps(rotator_backup.make_backup(self.candidate)), encoding="utf-8")
        with (mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before),
              mock.patch.object(rotator_backup, "read_history_rotator", return_value=self.before),
              mock.patch.object(rotator_file_restore.socket, "socket") as socket_factory):
            with self.assertRaisesRegex(ValueError, "history version changed"):
                self.run_restore("host", 7946, confirmed=True, history_version=3)
            socket_factory.assert_not_called()

    def test_requires_confirmation_and_fresh_matching_before_image(self):
        self.save_before()
        with (mock.patch.object(rotator_file_restore.socket, "socket") as socket_factory,
              mock.patch.object(rotator_backup, "read_ready_rotator") as read):
            with self.assertRaisesRegex(ValueError, "confirmation"):
                self.run_restore("host", 7946, confirmed=False)
            read.assert_not_called()
            read.return_value = self.candidate
            with self.assertRaisesRegex(ValueError, "no longer matches"):
                self.run_restore("host", 7946, confirmed=True)
            socket_factory.assert_not_called()

    def test_single_request_requires_post_write_verification(self):
        self.save_before()
        sock = FakeSocket()
        with (mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before),
              mock.patch.object(rotator_file_restore.socket, "socket", return_value=sock),
              mock.patch.object(rotator_backup, "verify_active_configuration", return_value=self.candidate) as verify):
            result = self.run_restore("host", 7946, confirmed=True)
        self.assertEqual(result, self.candidate)
        self.assertEqual(len(sock.requests), 2)
        self.assertTrue(sock.requests[0].endswith(b",CAP"))
        fields = sock.requests[1].decode("ascii").split(",")
        self.assertEqual(fields[2:], [self.before["hardware_id"], self.before["eeprom_hex"],
                                      self.candidate["eeprom_hex"]])
        verify.assert_called_once_with("host", 7946, self.candidate)

    def test_unknown_rejection_and_verification_failures(self):
        self.save_before()
        with mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before):
            for sock, exception in ((FakeSocket(fail=True), rotator_file_restore.RestoreOutcomeUnknown),
                                    (FakeSocket("UNKNOWN"), rotator_file_restore.RestoreOutcomeUnknown),
                                    (FakeSocket("MISMATCH"), ValueError)):
                with self.subTest(result=sock.result, fail=sock.fail), \
                     mock.patch.object(rotator_file_restore.socket, "socket", return_value=sock), \
                     mock.patch.object(rotator_backup, "verify_active_configuration",
                                       side_effect=TimeoutError("unavailable")):
                    with self.assertRaises(exception):
                        self.run_restore("host", 7946, confirmed=True)
                    self.assertEqual(len(sock.requests), 2)
            for result in ("RESTORED", "UNCHANGED"):
                with self.subTest(result=result), \
                     mock.patch.object(rotator_file_restore.socket, "socket", return_value=FakeSocket(result)), \
                     mock.patch.object(rotator_backup, "verify_active_configuration",
                                       side_effect=ValueError("active image differs")):
                    with self.assertRaises(rotator_file_restore.RestoreOutcomeUnknown):
                        self.run_restore("host", 7946, confirmed=True)

    def test_acknowledged_restore_and_missing_reply_diagnostics(self):
        self.save_before()
        with mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before):
            sock = FakeSocket("RESTORED_ACK")
            with (mock.patch.object(rotator_file_restore.socket, "socket", return_value=sock),
                  mock.patch.object(rotator_backup, "verify_active_configuration", return_value=self.candidate)):
                self.assertEqual(self.run_restore("host", 7946, confirmed=True), self.candidate)
            self.assertEqual(len(sock.requests), 3)
            nonce = sock.requests[1].decode("ascii").split(",")[1]
            self.assertEqual(sock.requests[2], f"RFPM_MAINT_ACK_V1,{nonce}".encode("ascii"))

            for sock, detail, failure in (
                (FakeSocket(fail=True), "found the requested image", None),
                (FakeSocket(fail=True), "could not confirm", ValueError("active image differs")),
                (FakeSocket(fail=True), "could not confirm", TimeoutError("unavailable")),
                (FakeSocket("RESTORED_ACK", fail_ack=True), "found the requested image", None),
            ):
                with self.subTest(detail=detail, fail_ack=sock.fail_ack), \
                     mock.patch.object(rotator_file_restore.socket, "socket", return_value=sock), \
                     mock.patch.object(rotator_backup, "verify_active_configuration",
                                       return_value=self.candidate, side_effect=failure) as verify:
                    with self.assertRaises(rotator_file_restore.RestoreOutcomeUnknown) as error:
                        self.run_restore("host", 7946, confirmed=True)
                    self.assertIn(detail, str(error.exception))
                    self.assertIn("not confirmed" if sock.fail_ack else "reply not received", str(error.exception))
                    self.assertEqual(len(sock.requests), 3 if sock.fail_ack else 2)
                    verify.assert_called_once_with("host", 7946, self.candidate, timeout=30)

    def test_missing_capability_never_sends_restore(self):
        self.save_before()
        sock = FakeSocket(fail_probe=True)
        with (mock.patch.object(rotator_backup, "read_ready_rotator", return_value=self.before),
              mock.patch.object(rotator_file_restore.socket, "socket", return_value=sock)):
            with self.assertRaisesRegex(TimeoutError, "capability unavailable"):
                self.run_restore("host", 7946, confirmed=True)
        self.assertEqual(len(sock.requests), 1)
        self.assertTrue(sock.requests[0].endswith(b",CAP"))

    def test_udp_restore_from_before_image_to_active_snapshot(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        port = server.getsockname()[1]
        requests, errors = [], []

        def respond():
            try:
                protocols = ("RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1", "RFPM_RECOVERY_V1",
                             "RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1", "RFPM_RECOVERY_V1",
                             "RFPM_FILE_RESTORE_V1", "RFPM_FILE_RESTORE_V1",
                             "RFPM_MAINT_ACK_V1",
                             "RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1")
                for protocol in protocols:
                    data, caller = server.recvfrom(512)
                    fields = data.decode("ascii").strip().split(",")
                    requests.append(fields)
                    if fields[0] != protocol:
                        raise ValueError(f"Unexpected protocol {fields[0]}")
                    if protocol == "RFPM_MAINT_ACK_V1":
                        if caller != write_peer or fields[1] != write_nonce:
                            raise ValueError("Acknowledgement peer or nonce changed")
                        server.sendto(data + b",ACCEPTED", caller)
                        continue
                    if protocol == "RFPM_RECOVERY_V1":
                        body = f"{protocol},{fields[1]},rotator-v1,{self.before['hardware_id']},READY"
                    elif protocol == "RFPM_FILE_RESTORE_V1":
                        if fields[2:] == ["CAP"]:
                            body = f"{protocol},{fields[1]},{self.before['hardware_id']},CAPABLE"
                        else:
                            if fields[2:] != [self.before["hardware_id"], self.before["eeprom_hex"],
                                              self.candidate["eeprom_hex"]]:
                                raise ValueError("Unexpected restore candidate")
                            write_peer, write_nonce = caller, fields[1]
                            body = f"{protocol},{fields[1]},{self.before['hardware_id']},RESTORED_ACK"
                    else:
                        image = self.candidate if len(requests) == 11 else self.before
                        body = (f"{protocol},{fields[1]},rotator-v1,{image['firmware']},"
                                f"{image['hardware_id']},{image['eeprom_hex']}")
                    server.sendto(f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii"), caller)
            except (OSError, ValueError) as error:
                errors.append(error)
            finally:
                server.close()

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            rotator_file_restore.prepare("127.0.0.1", port, self.candidate_path, self.before_path)
            result = self.run_restore("127.0.0.1", port, confirmed=True)
        finally:
            thread.join(timeout=5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(requests), 11)
        self.assertEqual(result, self.candidate)

    def test_udp_history_rollback_from_selection_to_active_snapshot(self):
        history_path = Path(self.tempdir.name) / "history.json"
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        port = server.getsockname()[1]
        requests, errors = [], []

        def respond():
            restored = False
            try:
                status_snapshot = ("RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1", "RFPM_RECOVERY_V1")
                status_history = ("RFPM_RECOVERY_V1", "RFPM_HISTORY_V1", "RFPM_RECOVERY_V1")
                protocols = (status_snapshot + status_history + status_snapshot +
                             status_snapshot + status_history +
                             ("RFPM_FILE_RESTORE_V1", "RFPM_FILE_RESTORE_V1",
                              "RFPM_RECOVERY_V1", "RFPM_SNAPSHOT_V1"))
                for protocol in protocols:
                    data, caller = server.recvfrom(512)
                    fields = data.decode("ascii").strip().split(",")
                    requests.append(fields)
                    if fields[0] != protocol:
                        raise ValueError(f"Unexpected protocol {fields[0]}")
                    if protocol == "RFPM_RECOVERY_V1":
                        body = f"{protocol},{fields[1]},rotator-v1,{self.before['hardware_id']},READY"
                    elif protocol == "RFPM_FILE_RESTORE_V1":
                        if fields[2:] == ["CAP"]:
                            body = f"{protocol},{fields[1]},{self.before['hardware_id']},CAPABLE"
                        else:
                            if fields[2:] != [self.before["hardware_id"], self.before["eeprom_hex"],
                                              self.candidate["eeprom_hex"]]:
                                raise ValueError("Unexpected restore candidate")
                            body = f"{protocol},{fields[1]},{self.before['hardware_id']},RESTORED"
                            restored = True
                    elif protocol == "RFPM_HISTORY_V1":
                        if fields[1] != "3":
                            raise ValueError("Unexpected history version")
                        body = (f"{protocol},{fields[1]},{fields[2]},rotator-v1,{self.candidate['firmware']},"
                                f"{self.candidate['hardware_id']},{self.candidate['eeprom_hex']}")
                    else:
                        image = self.candidate if restored else self.before
                        body = (f"{protocol},{fields[1]},rotator-v1,{image['firmware']},"
                                f"{image['hardware_id']},{image['eeprom_hex']}")
                    server.sendto(f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii"), caller)
            except (OSError, ValueError) as error:
                errors.append(error)
            finally:
                server.close()

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            candidate, before = rotator_file_restore.prepare_history(
                "127.0.0.1", port, 3, history_path, self.before_path)
            result = rotator_file_restore.restore(
                "127.0.0.1", port, history_path, self.before_path, confirmed=True,
                candidate_snapshot=candidate, before_snapshot=before, history_version=3)
        finally:
            thread.join(timeout=5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(requests), 19)
        self.assertEqual(rotator_backup.read_backup(history_path)["snapshot"], self.candidate)
        self.assertEqual(rotator_backup.read_backup(self.before_path)["snapshot"], self.before)
        self.assertEqual(result, self.candidate)


class RotatorConfigEditorTests(unittest.TestCase):
    def test_decode_and_encode_round_trip_and_validation(self):
        base_hex = "4705" + struct.pack("<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -130).hex()
        decoded = rotator_config_editor.decode_fields(base_hex)
        self.assertEqual(decoded, {
            "adc_low": 245, "adc_high": 775, "cw_limit": 359, "ccw_limit": 1,
            "start_pos": 1, "stall_dist": 4, "stall_timeout": 4000, "stop_band": 2, "offset": -130,
        })
        reencoded = rotator_config_editor.encode_fields(base_hex, decoded)
        self.assertEqual(reencoded, base_hex)

        updated = dict(decoded, cw_limit="350", offset="-45")
        new_hex = rotator_config_editor.encode_fields(base_hex, updated)
        self.assertTrue(new_hex.startswith("4705"))  # preserves marker & reserved byte 1
        self.assertEqual(rotator_config_editor.decode_fields(new_hex)["cw_limit"], 350)
        self.assertEqual(rotator_config_editor.decode_fields(new_hex)["offset"], -45)

        with self.assertRaisesRegex(ValueError, "must be different"):
            rotator_config_editor.encode_fields(base_hex, dict(decoded, adc_high=245))
        with self.assertRaisesRegex(ValueError, "between 0 and 360"):
            rotator_config_editor.encode_fields(base_hex, dict(decoded, cw_limit=400))
        with self.assertRaisesRegex(ValueError, "must be an integer"):
            rotator_config_editor.encode_fields(base_hex, dict(decoded, offset="abc"))


if __name__ == "__main__":
    unittest.main()
