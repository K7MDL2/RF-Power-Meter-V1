import ast
import contextlib
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time
import tkinter as tk
import unittest
from unittest import mock
import zlib

import eeprom_backup
import eeprom_backup_gui
import meter_backup
import meter_backup_gui


ROOT = Path(__file__).resolve().parent.parent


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

    def test_corruption_and_identity_changes_fail_closed(self):
        for mode, message in (("corrupt", "checksum mismatch"), ("identity", "identity changed")):
            with self.subTest(mode=mode), self.server(mode) as (port, _):
                with self.assertRaisesRegex(ValueError, message):
                    meter_backup.read_meter("127.0.0.1", port)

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


class MeterInspectionTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.position_dir = Path(folder.name)
        patcher = mock.patch.object(eeprom_backup_gui.window_position, "APP_DIR", folder.name)
        patcher.start()
        self.addCleanup(patcher.stop)

    def snapshot(self):
        image = bytearray(904)
        image[0] = ord("G")
        image[2:5] = bytes((2, 1, 1))
        image[5:9] = b"28.5"
        image[14] = 101
        image[16:23] = b"CALL123"
        struct.pack_into("<12s6f4B", image, 64, b"2M", 72.0, -0.02, 0.5,
                         73.0, -0.03, 0.6, 0x3d, 0xfe, 0xff, 0xfd)
        return {
            "device": "meter", "layout": "meter-v1",
            "firmware": "3.0.0-recovery-dev1", "hardware_id": "04e9e5010203",
            "eeprom_offset": 0, "eeprom_hex": image.hex(),
        }

    def test_backup_creation_checks_saved_file_before_reporting_success(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "meter.json"
            original_read = eeprom_backup.read_backup
            with mock.patch.object(eeprom_backup, "read_backup", wraps=original_read) as read:
                meter_backup.write_backup(path, self.snapshot())
            read.assert_called_once_with(path, meter_backup.validate_backup)
            self.assertEqual(original_read(path, meter_backup.validate_backup)["snapshot"], self.snapshot())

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
                self.assertIn("experimental snapshot firmware", confirm.call_args.args[1])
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
            def __init__(self, parent):
                pass

            def add_cascade(self, **kwargs):
                pass

            def add_separator(self):
                pass

            def add_command(self, label, command):
                commands[label] = command

        namespace = {
            "tk": mock.Mock(Tk=mock.Mock(return_value=root)), "Menu": Menu,
            "App": lambda: app, "ROTOR_ENABLE": 0, "hide_titlebar": False,
            "TRUE": True, "myTitle": "Meter", "meter_backup_gui": mock.Mock(),
            "rotator_backup_gui": mock.Mock(), "IPADDR_OF_METER": "192.168.2.123",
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
        commands["Backup Meter EEPROM..."]()
        namespace["meter_backup_gui"].backup_meter.assert_called_once_with(root, "192.168.2.123", 7941)
        commands["Inspect/Compare Meter Backups..."]()
        namespace["meter_backup_gui"].inspect_meter_backup.assert_called_once_with(root)
        root.geometry.reset_mock()
        namespace["read_window_position"] = lambda _: None
        namespace["ROTOR_ENABLE"] = 1
        namespace["main"]()
        root.geometry.assert_called_once_with("708x66+1202+2")


if __name__ == "__main__":
    unittest.main()
