import ast
import contextlib
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import unittest
from unittest import mock
import zlib

import eeprom_backup
import eeprom_backup_gui
import eeprom_restore
import meter_backup
import meter_backup_gui
import meter_file_backup


ROOT = Path(__file__).resolve().parent.parent


def valid_meter_image():
    image = bytearray(904)
    image[0] = ord("G")
    image[2:5] = bytes((2, 1, 1))
    for offset in (5, 9, 23, 27, 32, 36, 40, 44):
        image[offset:offset + 4] = b"1.00"
    for band in range(21):
        struct.pack_into("<12s6f4B", image, 64 + band * 40, b"2M",
                         72.0, -0.02, 0.5, 73.0, -0.03, 0.6,
                         0x3d, 0xfe, 0xff, 0xfd)
    image[5:9] = b"28.5"
    image[14] = 101
    image[16:23] = b"CALL123"
    return image


class MeterBackupTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        patcher = mock.patch.object(eeprom_backup_gui.window_position, "APP_DIR", folder.name)
        patcher.start()
        self.addCleanup(patcher.stop)

    @classmethod
    def setUpClass(cls):
        if not shutil.which("g++"):
            raise unittest.SkipTest("g++ is required for the firmware snapshot bridge")
        cls.temp = tempfile.TemporaryDirectory()
        cls.executable = Path(cls.temp.name) / ("bridge.exe" if os.name == "nt" else "bridge")
        subprocess.run(
            ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
             "-I", str(ROOT / "RFPM_Recovery" / "src"),
             "-I", str(ROOT / "RF_Wattmeter_Teensy41_PCB_V1"),
             str(ROOT / "RFPM_Recovery" / "tests" / "meter_snapshot_bridge.cpp"),
             "-o", str(cls.executable)], check=True,
        )

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    @contextlib.contextmanager
    def server(self, mode):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        process = subprocess.Popen(
            [str(self.executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, encoding="ascii", bufsize=1,
        )
        errors = []
        dropped = []

        def respond():
            try:
                while True:
                    request, caller = server.recvfrom(128)
                    if not request.endswith(b"\n"):
                        raise RuntimeError("Snapshot request was not newline terminated")
                    process.stdin.write(request.decode("ascii"))
                    process.stdin.flush()
                    response = process.stdout.readline().strip()
                    if not response:
                        raise RuntimeError("Firmware bridge stopped")
                    if mode == "drop" and b",GET," in request and not dropped:
                        dropped.append(True)
                        continue
                    if mode == "identity" and request.rstrip(b"\n").endswith(b",64"):
                        fields = response.split(",")
                        fields[5] = "04e9e5010204"
                        body = ",".join(fields[:-1])
                        response = f"{body},{zlib.crc32(body.encode('ascii')):08x}"
                    if mode == "file" and b",GET," in request:
                        fields = response.split(",")
                        fields[3] = "meter-file-v1"
                        body = ",".join(fields[:-1])
                        response = f"{body},{zlib.crc32(body.encode('ascii')):08x}"
                    if mode == "corrupt" and b",GET," in request:
                        response = response[:-1] + ("0" if response[-1] != "0" else "1")
                    server.sendto(response.encode("ascii"), caller)
                    if b",CLOSE," in request:
                        break
            except (OSError, UnicodeError, RuntimeError) as error:
                errors.append(error)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            yield server.getsockname()[1], dropped
        finally:
            thread.join(timeout=5)
            server.close()
            process.stdin.close()
            process.wait(timeout=5)
            process.stdout.close()
            self.assertFalse(thread.is_alive())
            self.assertEqual(errors, [])
            self.assertEqual(process.returncode, 0)

    def test_backup_against_firmware_protocol_and_retry(self):
        with self.server("drop") as (port, dropped):
            snapshot = meter_backup.read_meter("127.0.0.1", port)
        self.assertEqual(dropped, [True])
        self.assertEqual(snapshot["hardware_id"], "04e9e5010203")
        self.assertEqual(bytes.fromhex(snapshot["eeprom_hex"]),
                         b"G" + bytes(i & 255 for i in range(1, 904)))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "meter.json"
            eeprom_backup.write_backup(path, snapshot, meter_backup.validate_backup)
            original = path.read_text(encoding="utf-8")
            backup = eeprom_backup.read_backup(path, meter_backup.validate_backup)
            self.assertEqual(backup["snapshot"], snapshot)
            with self.assertRaises(FileExistsError):
                eeprom_backup.write_backup(path, snapshot, meter_backup.validate_backup)
            self.assertEqual(path.read_text(encoding="utf-8"), original)
            backup["snapshot"]["eeprom_hex"] = "47" + "00" * 903
            path.write_text(json.dumps(backup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                eeprom_backup.read_backup(path, meter_backup.validate_backup)

    def test_restore_preflight_with_firmware_snapshot_protocol(self):
        candidate = {
            "device": "meter", "layout": "meter-v1",
            "firmware": "3.0.0-recovery-dev1", "hardware_id": "04e9e5010203",
            "eeprom_offset": 0, "eeprom_hex": valid_meter_image().hex(),
        }
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            pre_restore_path = Path(folder) / "before.json"
            meter_backup.write_backup(candidate_path, candidate)
            with self.server("drop") as (port, dropped):
                result = subprocess.run(
                    [sys.executable, str(ROOT / "Desktop_App_190" / "eeprom_restore.py"),
                     "meter", "127.0.0.1", str(candidate_path), str(pre_restore_path),
                     "--port", str(port)],
                    capture_output=True, text=True, timeout=15)
            self.assertEqual(dropped, [True])
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("no restore was performed", result.stdout)
            current = meter_backup.read_backup(pre_restore_path)["snapshot"]
            self.assertEqual(bytes.fromhex(current["eeprom_hex"]),
                             b"G" + bytes(i & 255 for i in range(1, 904)))

    def test_corruption_and_identity_changes_fail_closed(self):
        for mode, message in (("corrupt", "checksum mismatch"), ("identity", "identity changed")):
            with self.subTest(mode=mode), self.server(mode) as (port, _):
                with self.assertRaisesRegex(ValueError, message):
                    meter_backup.read_meter("127.0.0.1", port)

    def test_file_configuration_is_not_accepted_as_eeprom(self):
        with self.server("file") as (port, _):
            with self.assertRaisesRegex(ValueError, "Unsupported meter EEPROM layout"):
                meter_backup.read_meter("127.0.0.1", port)

    def test_file_configuration_backup_is_distinct_and_verified(self):
        with self.server("file") as (port, _):
            snapshot = meter_file_backup.read_meter_file("127.0.0.1", port)
        self.assertEqual(snapshot["layout"], "meter-file-v1")
        self.assertEqual(bytes.fromhex(snapshot["image_hex"]),
                         b"G" + bytes(i & 255 for i in range(1, 904)))
        self.assertNotIn("eeprom_hex", snapshot)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "config.json"
            meter_file_backup.write_backup(path, snapshot)
            backup = meter_file_backup.read_backup(path)
            self.assertEqual(backup["snapshot"], snapshot)
            with self.assertRaisesRegex(ValueError, "Unsupported backup format"):
                meter_backup.read_backup(path)
            with self.assertRaises(FileExistsError):
                meter_file_backup.write_backup(path, snapshot)
            backup["snapshot"]["image_hex"] = "47" + "00" * 903
            path.write_text(json.dumps(backup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                meter_file_backup.read_backup(path)

    def test_file_configuration_reader_rejects_eeprom(self):
        with self.server("normal") as (port, _):
            with self.assertRaisesRegex(ValueError, "Unsupported meter configuration file layout"):
                meter_file_backup.read_meter_file("127.0.0.1", port)

    def test_interlock_response_is_reported_after_checksum_validation(self):
        body = b"RFPM_METER_V1,INTERLOCK"
        packet = body + f",{zlib.crc32(body):08x}".encode("ascii")
        with self.assertRaisesRegex(ValueError, "recovery interlock is active"):
            meter_backup.parse_packet(packet, "0123456789abcdef")
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            meter_backup.parse_packet(packet[:-1] + (b"0" if packet[-1:] != b"0" else b"1"),
                                      "0123456789abcdef")

    def test_legacy_meter_response_explains_firmware_and_does_not_send_close(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)
        requests = []
        errors = []

        def respond():
            try:
                request, caller = server.recvfrom(128)
                requests.append(request)
                server.sendto(b"101,170,2M,10.0,0.0\r\n", caller)
                server.settimeout(0.5)
                try:
                    requests.append(server.recvfrom(128)[0])
                except socket.timeout:
                    pass
            except OSError as error:
                errors.append(error)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with self.assertRaisesRegex(ValueError, "may not have the experimental snapshot firmware"):
                meter_backup.read_meter("127.0.0.1", server.getsockname()[1])
        finally:
            thread.join(timeout=5)
            server.close()
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(requests), 1)
        self.assertTrue(requests[0].startswith(b"RFPM_METER_V1,START,"))
        self.assertTrue(requests[0].endswith(b"\n"))

    def test_real_tk_backup_against_firmware_bridge(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        try:
            with tempfile.TemporaryDirectory() as folder, self.server("drop") as (port, _):
                path = Path(folder) / "meter.json"
                with (mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True),
                      mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value=str(path)),
                      mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
                      mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error):
                    meter_backup_gui.backup_meter(root, "127.0.0.1", port)
                    deadline = time.monotonic() + 10
                    while not info.called and not error.called and time.monotonic() < deadline:
                        root.update()
                        time.sleep(0.01)
                    self.assertFalse(error.called, str(error.call_args))
                    info.assert_called_once()
                    snapshot = meter_backup.read_backup(path)["snapshot"]
                    self.assertEqual(bytes.fromhex(snapshot["eeprom_hex"]),
                                     b"G" + bytes(i & 255 for i in range(1, 904)))
        finally:
            root.destroy()


class RestoreValidationParityTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is required for firmware validation parity")
    def test_candidate_checks_match_firmware_structural_checks(self):
        meter = valid_meter_image()
        rotator = bytearray(b"G\xff" + struct.pack("<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -15))
        cases = [("meter", meter, True), ("rotator", rotator, True)]

        def altered(device, image, offset, data, valid):
            changed = image.copy()
            changed[offset:offset + len(data)] = data
            cases.append((device, changed, valid))

        cases.append(("meter", meter[:-1], False))
        altered("meter", meter, 0, b"R", False)
        altered("meter", meter, 3, b"\x15", False)
        for value, valid in ((b"oops", False), (b"1e99", False), (b" 1.0", True),
                             (b"0x1\0", True), (b"+.5 ", True), (b"1\0xx", True),
                             (b"nan ", False), (b"\xff1.0", False)):
            altered("meter", meter, 23, value, valid)
        altered("meter", meter, 64 + 20 * 40, b"A" * 12, False)
        altered("meter", meter, 80, struct.pack("<I", 0x80000000), False)
        altered("meter", meter, 64 + 20 * 40 + 28, struct.pack("<I", 0), False)
        altered("meter", meter, 96, struct.pack("<I", 0x7f800000), False)
        altered("meter", meter, 64 + 20 * 40 + 12, struct.pack("<I", 0x7fc00000), False)
        cases.append(("rotator", rotator[:-1], False))
        altered("rotator", rotator, 0, b"R", False)
        altered("rotator", rotator, 4, bytes(rotator[2:4]), False)

        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("validation.exe" if os.name == "nt" else "validation")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "restore_validation_bridge.cpp"),
                 "-o", str(exe)], check=True)
            result = subprocess.run(
                [str(exe)], input="".join(f"{device} {image.hex()}\n" for device, image, _ in cases),
                capture_output=True, text=True, check=True)
        lines = result.stdout.splitlines()
        self.assertEqual(len(lines), len(cases))
        for (device, image, expected), line in zip(cases, lines):
            with self.subTest(device=device, firmware_result=line):
                firmware_valid = int(line.split()[0]) == 0
                try:
                    eeprom_restore.validate_candidate_image(device, image)
                    desktop_valid = True
                except ValueError:
                    desktop_valid = False
                self.assertEqual(firmware_valid, expected)
                self.assertEqual(desktop_valid, expected)


class MeterInspectionTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.position_dir = Path(folder.name)
        patcher = mock.patch.object(eeprom_backup_gui.window_position, "APP_DIR", folder.name)
        patcher.start()
        self.addCleanup(patcher.stop)

    def snapshot(self):
        return {
            "device": "meter", "layout": "meter-v1",
            "firmware": "3.0.0-recovery-dev1", "hardware_id": "04e9e5010203",
            "eeprom_offset": 0, "eeprom_hex": valid_meter_image().hex(),
        }

    def test_backup_creation_checks_saved_file_before_reporting_success(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "meter.json"
            original_read = eeprom_backup.read_backup
            with mock.patch.object(eeprom_backup, "read_backup", wraps=original_read) as read:
                meter_backup.write_backup(path, self.snapshot())
            read.assert_called_once_with(path, meter_backup.validate_backup)
            self.assertEqual(original_read(path, meter_backup.validate_backup)["snapshot"], self.snapshot())

    def test_restore_preflight_checks_identity_and_saves_verified_current_image(self):
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            pre_restore_path = Path(folder) / "before.json"
            candidate = self.snapshot()
            current = self.snapshot()
            current["firmware"] = "3.0.0-recovery-dev2"
            image = bytearray.fromhex(current["eeprom_hex"])
            image[14] = 102
            current["eeprom_hex"] = image.hex()
            meter_backup.write_backup(candidate_path, candidate)
            with mock.patch.object(meter_backup, "read_meter", return_value=current) as read:
                selected, live = eeprom_restore.prepare_restore(
                    "meter", "192.0.2.1", 7941, candidate_path, pre_restore_path)
            read.assert_called_once_with("192.0.2.1", 7941)
            self.assertEqual(selected, candidate)
            self.assertEqual(live, current)
            self.assertEqual(meter_backup.read_backup(pre_restore_path)["snapshot"], current)

    def test_restore_preflight_fails_closed_before_backup_or_on_readback_failure(self):
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            pre_restore_path = Path(folder) / "before.json"
            meter_backup.write_backup(candidate_path, self.snapshot())
            wrong_device = self.snapshot()
            wrong_device["hardware_id"] = "04e9e5010204"
            with mock.patch.object(meter_backup, "read_meter", return_value=wrong_device):
                with self.assertRaisesRegex(ValueError, "hardware ID"):
                    eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941,
                                                   candidate_path, pre_restore_path)
            self.assertFalse(pre_restore_path.exists())
            invalid = self.snapshot()
            invalid["eeprom_hex"] = "00"
            with mock.patch.object(meter_backup, "read_meter", return_value=invalid):
                with self.assertRaisesRegex(ValueError, "EEPROM image"):
                    eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941,
                                                   candidate_path, pre_restore_path)
            self.assertFalse(pre_restore_path.exists())
            original = candidate_path.read_bytes()
            with mock.patch.object(meter_backup, "read_meter", return_value=self.snapshot()):
                with self.assertRaises(FileExistsError):
                    eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941,
                                                   candidate_path, candidate_path)
                self.assertEqual(candidate_path.read_bytes(), original)
                with mock.patch.object(eeprom_backup, "read_backup", side_effect=[
                        meter_backup.read_backup(candidate_path), OSError("readback unavailable")]):
                    with self.assertRaisesRegex(OSError, "readback unavailable"):
                        eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941,
                                                       candidate_path, pre_restore_path)
            self.assertTrue(pre_restore_path.exists())

    def test_restore_preflight_rejects_bad_candidate_before_contacting_meter(self):
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            meter_backup.write_backup(candidate_path, self.snapshot())
            backup = json.loads(candidate_path.read_text(encoding="utf-8"))
            backup["snapshot"]["hardware_id"] = "04e9e5010204"
            candidate_path.write_text(json.dumps(backup), encoding="utf-8")
            with mock.patch.object(meter_backup, "read_meter") as read:
                with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                    eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941, candidate_path,
                                                   Path(folder) / "before.json")
            read.assert_not_called()

    def test_restore_preflight_rejects_structurally_unsafe_candidate_before_contact(self):
        image = valid_meter_image()
        bad_images = []
        bad = image.copy()
        bad[3] = 21
        bad_images.append((bad, "Invalid selected band"))
        bad = image.copy()
        bad[23:27] = b"oops"
        bad_images.append((bad, "Invalid numeric setting"))
        bad = image.copy()
        bad[64:76] = b"A" * 12
        bad_images.append((bad, "Unterminated band name"))
        bad = image.copy()
        struct.pack_into("<I", bad, 80, 0x80000000)
        bad_images.append((bad, "Zero calibration slope"))
        bad = image.copy()
        struct.pack_into("<I", bad, 96, 0x7f800000)
        bad_images.append((bad, "Non-finite calibration"))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "candidate.json"
            for bad, message in bad_images:
                with self.subTest(message=message):
                    candidate = self.snapshot()
                    candidate["eeprom_hex"] = bad.hex()
                    candidate_path = Path(folder) / (message.replace(" ", "-") + ".json")
                    meter_backup.write_backup(candidate_path, candidate)
                    with mock.patch.object(meter_backup, "read_meter") as read:
                        with self.assertRaisesRegex(ValueError, message):
                            eeprom_restore.prepare_restore("meter", "192.0.2.1", 7941,
                                                           candidate_path, path)
                    read.assert_not_called()
                    self.assertFalse(path.exists())

    def test_backup_creation_rejects_bad_readback(self):
        original_read = eeprom_backup.read_backup
        for failure in ("corrupt", "replaced", "unreadable"):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "meter.json"

                def readback(saved_path, validate):
                    if failure == "unreadable":
                        raise OSError("readback unavailable")
                    backup = json.loads(saved_path.read_text(encoding="utf-8"))
                    image = bytearray.fromhex(backup["snapshot"]["eeprom_hex"])
                    image[1] ^= 1
                    backup["snapshot"]["eeprom_hex"] = image.hex()
                    if failure == "replaced":
                        backup = eeprom_backup.make_backup(backup["snapshot"])
                    saved_path.write_text(json.dumps(backup), encoding="utf-8")
                    return original_read(saved_path, validate)

                message = {"corrupt": "checksum mismatch", "replaced": "verification mismatch",
                           "unreadable": "readback unavailable"}[failure]
                with mock.patch.object(eeprom_backup, "read_backup", side_effect=readback):
                    with self.assertRaisesRegex((OSError, ValueError), message):
                        meter_backup.write_backup(path, self.snapshot())
                self.assertTrue(path.exists())

    def test_decodes_and_compares_all_bytes_including_reserved(self):
        first = eeprom_backup.make_backup(self.snapshot())
        changed = self.snapshot()
        image = bytearray.fromhex(changed["eeprom_hex"])
        image[1] = 7
        image[5:9] = b"29.0"
        struct.pack_into("<f", image, 76, 80.5)
        image[103] = 42
        changed["eeprom_hex"] = image.hex()
        changed["hardware_id"] = "04e9e5010204"
        second = eeprom_backup.make_backup(changed)
        report = meter_backup.describe_backups(first, second)
        self.assertIn("calibration values are not validated", report)
        self.assertIn("Meter ID: 101 (0x65)", report)
        self.assertIn("High voltage maximum (stored ASCII): '28.5' -> '29.0'", report)
        self.assertIn("Band 00 Name: '2M'", report)
        self.assertIn("Band 00 Forward coupling: 72 -> 80.5", report)
        self.assertIn("Band 00 Port C output pattern: 253 (0xfd) -> 42 (0x2a)", report)
        self.assertIn("WARNING: backups are from different devices.", report)
        self.assertIn("0x0001: 00 -> 07", report)
        self.assertIn("0x0067: fd -> 2a", report)
        second["snapshot"]["eeprom_hex"] = first["snapshot"]["eeprom_hex"]
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            meter_backup.describe_backups(first, second)

    def test_file_backup_inspection_marks_state_bytes_as_not_current(self):
        snapshot = {
            "device": "meter", "layout": "meter-file-v1",
            "firmware": "test", "hardware_id": "04e9e5010203",
            "image_hex": valid_meter_image().hex(),
        }
        with tempfile.TemporaryDirectory() as folder:
            path1, path2 = Path(folder) / "first.json", Path(folder) / "second.json"
            meter_file_backup.write_backup(path1, snapshot)
            image = bytearray.fromhex(snapshot["image_hex"])
            image[3] = 2
            image[14] = 102
            snapshot["image_hex"] = image.hex()
            meter_file_backup.write_backup(path2, snapshot)
            first = meter_file_backup.read_backup(path1)
            second = meter_file_backup.read_backup(path2)
            report = meter_file_backup.describe_backups(first, second)
            self.assertIn("current EEPROM operating state", report)
            self.assertIn("Selected band (file byte, not current state):", report)
            self.assertIn("Meter ID: 101 (0x65) -> 102 (0x66)", report)
            self.assertIn("Changed configuration bytes:", report)
            second["snapshot"]["image_hex"] = first["snapshot"]["image_hex"]
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                meter_file_backup.describe_backups(first, second)

    def test_file_backup_gui_confirms_and_uses_file_format(self):
        with (mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True) as confirm,
              mock.patch.object(eeprom_backup_gui, "backup") as backup,
              mock.patch.object(eeprom_backup_gui, "inspect") as inspect):
            meter_backup_gui.backup_meter_file(None, "192.168.2.190", 7941)
            self.assertIn("isolated trusted network", confirm.call_args.args[1])
            self.assertIn("file-backed meter firmware", confirm.call_args.args[1])
            self.assertIn("Current EEPROM operating state", confirm.call_args.args[1])
            backup.assert_called_once_with(None, "192.168.2.190", 7941, "Meter",
                                           meter_file_backup.read_meter_file,
                                           meter_file_backup.write_backup,
                                           medium="configuration file")
            meter_backup_gui.inspect_meter_file_backup(None)
            inspect.assert_called_once_with(None, "Meter", meter_file_backup.read_backup,
                                            meter_file_backup.describe_backups,
                                            medium="configuration file")
            confirm.return_value = False
            meter_backup_gui.backup_meter_file(None, "192.168.2.190", 7941)
            backup.assert_called_once()

    def test_gui_confirms_target_saves_and_refuses_overwrite(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "meter.json")
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True) as confirm,
                  mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value=path) as save,
                  mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(eeprom_backup_gui.tk, "Label"),
                  mock.patch.object(eeprom_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(meter_backup, "read_meter", return_value=self.snapshot()) as read,
                  mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
                  mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error):
                meter_backup_gui.backup_meter(None, "192.168.2.190", 7941)
                self.assertIn("192.168.2.190:7941", confirm.call_args.args[1])
                self.assertIn("snapshot-capable EEPROM firmware", confirm.call_args.args[1])
                self.assertIn("redirect telemetry", confirm.call_args.args[1])
                read.assert_called_once_with("192.168.2.190", 7941)
                self.assertEqual(meter_backup.read_backup(path)["snapshot"], self.snapshot())
                info.assert_called_once()
                before = Path(path).read_bytes()
                meter_backup_gui.backup_meter(None, "192.168.2.190", 7941)
                error.assert_called_once()
                self.assertEqual(Path(path).read_bytes(), before)
                info.reset_mock()
                error.reset_mock()
                save.return_value = str(Path(folder) / "readback-failed.json")
                with mock.patch.object(eeprom_backup, "read_backup", side_effect=OSError("readback unavailable")):
                    meter_backup_gui.backup_meter(None, "192.168.2.190", 7941)
                info.assert_not_called()
                error.assert_called_once()
                self.assertIn("readback unavailable", error.call_args.args[1])
                self.assertIn("incomplete or unverified", error.call_args.args[1])
                self.assertTrue(Path(save.return_value).exists())

    def test_gui_cancel_and_inspection_validation(self):
        with (mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=False),
              mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename") as save):
            meter_backup_gui.backup_meter(None, "192.168.2.190", 7941)
            save.assert_not_called()
        with tempfile.TemporaryDirectory() as folder:
            first = Path(folder) / "first.json"
            second = Path(folder) / "second.json"
            meter_backup.write_backup(first, self.snapshot())
            second.write_text("invalid json", encoding="utf-8")
            with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename",
                                    side_effect=[str(first), str(second)]),
                  mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True),
                  mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error,
                  mock.patch.object(eeprom_backup_gui.tk, "Toplevel") as window):
                meter_backup_gui.inspect_meter_backup(None)
                error.assert_called_once()
                window.assert_not_called()

    def test_preflight_gui_reports_read_only_results_for_both_devices(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        for device, port in (("meter", 7941), ("rotator", 7946)):
            with self.subTest(device=device):
                progress = mock.Mock()
                progress.after.side_effect = lambda delay, callback: callback()
                candidate = {"firmware": "candidate-version"}
                current = {"firmware": "current-version", "hardware_id": "device-id"}
                with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename", return_value="candidate.json"),
                      mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value="before.json"),
                      mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True) as confirm,
                      mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
                      mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=progress),
                      mock.patch.object(eeprom_backup_gui.tk, "Label"),
                      mock.patch.object(eeprom_backup_gui.threading, "Thread", InlineThread),
                      mock.patch.object(eeprom_backup_gui.window_position, "track_auxiliary_window") as track,
                      mock.patch.object(eeprom_restore, "prepare_restore", return_value=(candidate, current)) as prepare):
                    eeprom_backup_gui.preflight(None, "192.0.2.1", port, device)
                    prepare.assert_called_once_with(device, "192.0.2.1", port, "candidate.json", "before.json")
                    self.assertIn(f"192.0.2.1:{port}", confirm.call_args.args[1])
                    self.assertIn("does not restore", confirm.call_args.args[1])
                    if device == "meter":
                        self.assertIn("may redirect telemetry", confirm.call_args.args[1])
                    report = info.call_args.args[1]
                    for text in ("device-id", "candidate-version", "current-version", "before.json",
                                 "no restore was performed", "not authenticated", "physical safety"):
                        self.assertIn(text, report)
                    track.assert_called_once_with(
                        progress, f"pyRFPowerMeter_{device}_preflight_window.json", allow_close=False)
                    progress.destroy.assert_called_once()

    def test_preflight_gui_cancellation_and_failure(self):
        for candidate, before, confirm in (("", "before.json", True),
                                           ("candidate.json", "", True),
                                           ("candidate.json", "before.json", False)):
            with self.subTest(candidate=candidate, before=before, confirm=confirm):
                with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename", return_value=candidate),
                      mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value=before),
                      mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=confirm),
                      mock.patch.object(eeprom_restore, "prepare_restore") as prepare,
                      mock.patch.object(eeprom_backup_gui.tk, "Toplevel") as progress):
                    eeprom_backup_gui.preflight(None, "192.0.2.1", 7941, "meter")
                    prepare.assert_not_called()
                    progress.assert_not_called()

        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        progress = mock.Mock()
        progress.after.side_effect = lambda delay, callback: callback()
        with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename", return_value="candidate.json"),
              mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value="before.json"),
              mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True),
              mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error,
              mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
              mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=progress),
              mock.patch.object(eeprom_backup_gui.tk, "Label"),
              mock.patch.object(eeprom_backup_gui.window_position, "track_auxiliary_window"),
              mock.patch.object(eeprom_backup_gui.threading, "Thread", InlineThread),
              mock.patch.object(eeprom_restore, "prepare_restore", side_effect=ValueError("hardware ID mismatch"))):
            eeprom_backup_gui.preflight(None, "192.0.2.1", 7941, "meter")
            self.assertIn("hardware ID mismatch", error.call_args.args[1])
            self.assertIn("incomplete or unverified", error.call_args.args[1])
            info.assert_not_called()
            progress.destroy.assert_called_once()

    def test_real_tk_preflight_saves_both_device_snapshots(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        try:
            for device, client, read_name, snapshot in (
                ("meter", meter_backup, "read_meter", self.snapshot()),
                ("rotator", eeprom_restore.rotator_backup, "read_rotator", {
                    "device": "rotator", "layout": "rotator-v1",
                    "firmware": "3.0.0-recovery-dev1", "hardware_id": "04e9e5010203",
                    "eeprom_offset": 0,
                    "eeprom_hex": (b"G\xff" + struct.pack(
                        "<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -15)).hex(),
                }),
            ):
                with self.subTest(device=device), tempfile.TemporaryDirectory() as folder:
                    candidate = Path(folder) / "candidate.json"
                    before = Path(folder) / "before.json"
                    client.write_backup(candidate, snapshot)
                    with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename",
                                            return_value=str(candidate)),
                          mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename",
                                            return_value=str(before)),
                          mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True),
                          mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
                          mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error,
                          mock.patch.object(client, read_name, return_value=snapshot)):
                        port = 7941 if device == "meter" else 7946
                        eeprom_backup_gui.preflight(root, "192.0.2.1", port, device)
                        deadline = time.monotonic() + 5
                        while not info.called and not error.called and time.monotonic() < deadline:
                            root.update()
                            time.sleep(0.01)
                        error.assert_not_called()
                        info.assert_called_once()
                        self.assertEqual(client.read_backup(before)["snapshot"], snapshot)
                        self.assertFalse(any(isinstance(child, tk.Toplevel)
                                             for child in root.winfo_children()))
        finally:
            root.destroy()

    def test_real_tk_inspection_displays_comparison(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        try:
            with tempfile.TemporaryDirectory() as folder:
                first = Path(folder) / "first.json"
                second = Path(folder) / "second.json"
                meter_backup.write_backup(first, self.snapshot())
                changed = self.snapshot()
                image = bytearray.fromhex(changed["eeprom_hex"])
                image[14] = 102
                changed["eeprom_hex"] = image.hex()
                meter_backup.write_backup(second, changed)
                with (mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename",
                                        side_effect=[str(first), str(second)]),
                      mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=True)):
                    meter_backup_gui.inspect_meter_backup(root)
                    root.update()
                window = next(child for child in root.winfo_children() if isinstance(child, tk.Toplevel))
                text = next(child for child in window.winfo_children() if isinstance(child, tk.Text))
                self.assertIn("Meter ID: 101 (0x65) -> 102 (0x66)", text.get("1.0", "end"))
                self.assertEqual(text.cget("state"), "disabled")
        finally:
            root.destroy()

    def test_backup_progress_and_inspection_positions_are_independent(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        release = threading.Event()
        try:
            with (mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value="unused.json"),
                  mock.patch.object(eeprom_backup_gui.filedialog, "askopenfilename", return_value="unused.json"),
                  mock.patch.object(eeprom_backup_gui.messagebox, "askyesno", return_value=False),
                  mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info):
                for index, device in enumerate(("Meter", "Rotator")):
                    x, y = 130 + index * 80, 140 + index * 60
                    backup_position = self.position_dir / f"pyRFPowerMeter_{device.lower()}_backup_window.json"
                    inspect_position = self.position_dir / f"pyRFPowerMeter_{device.lower()}_inspection_window.json"
                    for attempt in range(2):
                        release.clear()

                        def read_snapshot(host, port):
                            if not release.wait(5):
                                raise ValueError("test timed out")
                            return {"hardware_id": device}

                        info.reset_mock()
                        eeprom_backup_gui.backup(root, "127.0.0.1", 1, device, read_snapshot,
                                                 lambda path, snapshot: None)
                        root.update()
                        window = next(child for child in root.winfo_children() if isinstance(child, tk.Toplevel))
                        if attempt:
                            self.assertEqual((window.winfo_x(), window.winfo_y()), (x, y))
                        else:
                            window.geometry(f"+{x}+{y}")
                            root.update()
                            window.tk.eval(window.protocol("WM_DELETE_WINDOW"))
                            self.assertTrue(window.winfo_exists())
                        release.set()
                        deadline = time.monotonic() + 5
                        while not info.called and time.monotonic() < deadline:
                            root.update()
                            time.sleep(0.01)
                        info.assert_called_once()
                        self.assertEqual(json.loads(backup_position.read_text(encoding="utf-8")), {"x": x, "y": y})

                    for attempt in range(2):
                        eeprom_backup_gui.inspect(root, device, lambda path: {}, lambda first, second: "inspection")
                        root.update()
                        window = next(child for child in root.winfo_children() if isinstance(child, tk.Toplevel))
                        if attempt:
                            self.assertEqual((window.winfo_x(), window.winfo_y()), (x + 25, y + 25))
                        else:
                            window.geometry(f"+{x + 25}+{y + 25}")
                            root.update()
                        window.tk.eval(window.protocol("WM_DELETE_WINDOW"))
                        self.assertEqual(json.loads(inspect_position.read_text(encoding="utf-8")),
                                         {"x": x + 25, "y": y + 25})
                self.assertEqual(len(list(self.position_dir.glob("*_window.json"))), 4)
        finally:
            release.set()
            root.destroy()

    def test_menu_uses_current_configured_meter_address(self):
        source = (ROOT / "Desktop_App_190" / "pyRFPowerMeter.py").read_text(encoding="utf-8")
        main = next(node for node in ast.parse(source).body
                    if isinstance(node, ast.FunctionDef) and node.name == "main")
        root = mock.Mock()
        root.winfo_screenwidth.return_value = 1920
        root.winfo_screenheight.return_value = 1080
        app = mock.Mock()
        commands = {}

        class Menu:
            def __init__(self, parent, **kwargs):
                pass

            def add_cascade(self, **kwargs):
                pass

            def add_separator(self):
                pass

            def add_command(self, label, command):
                commands[label] = command

        namespace = {
            "tk": mock.Mock(Tk=mock.Mock(return_value=root)), "Menu": Menu,
            "App": lambda master: app, "ROTOR_ENABLE": 0, "hide_titlebar": False,
            "TRUE": True, "myTitle": "Meter", "meter_backup_gui": mock.Mock(),
            "rotator_backup_gui": mock.Mock(), "eeprom_backup_gui": mock.Mock(),
            "IPADDR_OF_METER": "192.168.2.123",
            "PORTNUM_OF_METER_SENDTO": 7941, "IPADDR_OF_ROTOR": "192.168.2.189",
            "PORTNUM_OF_ROTOR_SENDTO": 7946, "read_window_position": lambda _: (-100, 100),
            "remember_window_position": mock.Mock(), "debug_log": mock.Mock(),
        }
        exec(compile(ast.Module(body=[main], type_ignores=[]), "<meter menu>", "exec"), namespace)
        namespace["main"]()
        root.geometry.assert_called_once_with("708x44+-100+100")
        commands["Exit"]()
        app.exit_protocol.assert_called_once()
        commands["Show Debug Log..."]()
        namespace["debug_log"].show.assert_called_once_with(root)
        commands["Backup Meter Configuration..."]()
        namespace["meter_backup_gui"].backup_meter_file.assert_called_once_with(root, "192.168.2.123", 7941)
        commands["Inspect / Compare Meter Backups..."]()
        namespace["meter_backup_gui"].inspect_meter_file_backup.assert_called_once_with(root)
        commands["Backup Legacy Meter EEPROM (v3.0)..."]()
        namespace["meter_backup_gui"].backup_meter.assert_called_once_with(root, "192.168.2.123", 7941)
        namespace["IPADDR_OF_METER"] = "192.0.2.10"
        namespace["IPADDR_OF_ROTOR"] = "192.0.2.11"
        commands["Restore Meter Configuration..."]()
        namespace["meter_backup_gui"].restore_meter_file.assert_called_once_with(root, "192.0.2.10", 7941)
        commands["Restore Rotor Configuration..."]()
        namespace["rotator_backup_gui"].restore_file.assert_called_once_with(root, "192.0.2.11", 7946)
        root.geometry.reset_mock()
        namespace["read_window_position"] = lambda _: None
        namespace["ROTOR_ENABLE"] = 1
        namespace["main"]()
        root.geometry.assert_called_once_with("708x66+1202+2")


if __name__ == "__main__":
    unittest.main()
