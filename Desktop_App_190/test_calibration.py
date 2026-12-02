import ast
import json
import math
import os
import tempfile
import time
import tkinter as tk
import types
import unittest
from pathlib import Path
from unittest import mock
import debug_output
import window_position


def load_classes(path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    classes = [node for node in tree.body if isinstance(node, ast.ClassDef)
               and node.name in ("PowerCalibration", "Power_Data")]
    namespace = {"math": math, "time": time}
    exec(compile(ast.Module(body=classes, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


def load_functions(path, names, namespace):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in names]
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


class Widget:
    def __init__(self, value=""):
        self.value = value
        self.state = None

    def get(self):
        return self.value

    def config(self, **kwargs):
        self.state = kwargs.get("state", self.state)
        self.text = kwargs.get("text", "")

    def after(self, delay, callback, *args):
        self.pending = (callback, args)


class CalibrationCases:
    def setUp(self):
        self.namespace = load_classes(self.app_path)
        namespace = self.namespace
        self.commands = []
        self.errors = []
        namespace["meter_data"] = ["101", "170", "144MHz"]
        namespace["cal_response"] = (0, "", "", "", ())
        namespace["Send_Mtr_Cmds"] = lambda: types.SimpleNamespace(
            send_meter_cmd=lambda *args: self.commands.append(args))
        namespace["tkinter"] = types.SimpleNamespace(messagebox=types.SimpleNamespace(
            showerror=lambda *args: self.errors.append(args)))
        self.window = namespace["PowerCalibration"]()
        self.window.cal_band = None
        self.window.cal_points = {}
        self.window.P_Units = Widget("Watts")
        self.window.Pwr_Hi = Widget("100")
        self.window.Pwr_Lo = Widget("10")
        for name in ("Cal_Hi_btn", "Cal_Lo_btn", "Cal_Fwd_btn", "Cal_Ref_btn",
                     "Cal_HiV_F_Text", "Cal_HiV_R_Text", "Cal_LoV_F_Text",
                     "Cal_LoV_R_Text", "Cfg_Band_label"):
            setattr(self.window, name, Widget())

    def acknowledge(self, command, values):
        namespace = self.namespace
        previous = namespace["cal_response"][0]
        namespace["cal_response"] = (previous + 1, "161", "144MHz", command, values)
        callback, args = self.window.Cfg_Band_label.pending
        callback(*args)

    def test_watts_points_and_forward_calculation(self):
        self.window.Cal_Hi()
        self.assertEqual(self.commands[-1], ("79", "100.0", True))
        self.assertEqual(self.window.Cal_Fwd_btn.state, "disabled")
        self.acknowledge("79", ("1.00000", "0", "1.20000", "0"))
        self.window.Cal_Lo()
        self.assertEqual(self.commands[-1], ("77", "10.0", True))
        self.acknowledge("77", ("1.00000", "1.20000", "1.20000", "1.40000"))
        self.assertEqual(self.window.cal_points[True][0], 50.0)
        self.assertEqual(self.window.cal_points[False][0], 40.0)
        self.window.Cal_Fwd()
        self.assertEqual(self.commands[-1], ("75", "", True))

    def test_invalid_inputs_and_identical_voltages(self):
        self.window.Pwr_Hi.value = "nan"
        self.window.Cal_Hi()
        self.window.Pwr_Hi.value = "0"
        self.window.Cal_Hi()
        self.assertEqual(len(self.errors), 2)
        self.assertFalse(self.commands)
        self.window.cal_band = "144MHz"
        self.window.cal_points = {True: (50.0, 1.0, 2.0), False: (40.0, 1.0, 2.2)}
        self.window.Cal_Fwd()
        self.assertEqual(len(self.errors), 3)
        self.assertFalse(self.commands)

    def test_wrong_ack_and_timeout_do_not_mark_point_measured(self):
        self.window.Cal_Hi()
        self.namespace["cal_response"] = (1, "161", "144MHz", "77", ("1", "2", "3", "4"))
        callback, args = self.window.Cfg_Band_label.pending
        callback(*args[:-1], time.monotonic() - 1)
        self.assertEqual(self.window.cal_points, {})
        self.assertEqual(self.window.Cal_Fwd_btn.state, "disabled")
        self.assertTrue(self.errors)

    def test_dbm_zero_and_band_change(self):
        self.window.P_Units.value = "dBm"
        self.window.Pwr_Hi.value = "0"
        self.window.Cal_Hi()
        self.assertEqual(self.commands[-1], ("78", "0.0", True))
        self.acknowledge("78", ("1", "0", "2", "0"))
        self.namespace["meter_data"][2] = "432MHz"
        self.window.Cal_Fwd()
        self.assertEqual(len(self.commands), 1)
        self.assertTrue(self.errors)

    def test_meter_progress_messages_reach_pending_measurement(self):
        self.namespace["myRig_meter_ID"] = "101"
        self.namespace["cal_flag"] = 0
        self.window.Cal_Hi()
        self.namespace["Power_Data"]().get_power_data("101,161,144MHz,1.00000,0.00000,1.20000,0.00000,79\r\n")
        callback, args = self.window.Cfg_Band_label.pending
        callback(*args)
        self.assertEqual(self.window.cal_points[True], (50.0, 1.0, 1.2))
        self.assertEqual(self.window.Cal_HiV_F_Text.text, "F:1.00000VDC")

    def test_legacy_meter_progress_without_command_field(self):
        self.namespace["myRig_meter_ID"] = "101"
        self.namespace["cal_flag"] = 0
        self.window.Cal_Hi()
        self.namespace["Power_Data"]().get_power_data("101,161,144MHz,1.00000,0.00000,1.20000,0.00000\r\n")
        callback, args = self.window.Cfg_Band_label.pending
        callback(*args)
        self.assertEqual(self.window.cal_points[True], (50.0, 1.0, 1.2))


class Calibration190Tests(CalibrationCases, unittest.TestCase):
    app_path = Path(__file__).with_name("pyRFPowerMeter.py")


class CalibrationCabinetTests(CalibrationCases, unittest.TestCase):
    app_path = Path(__file__).parent.parent / "Desktop_App" / "pyRFPowerMeter.py"


class ConfigurationTests(unittest.TestCase):
    def test_instance_defaults_and_sensor_controls(self):
        for path, expected, sensor_controls in (
            (CalibrationCabinetTests.app_path,
             ("Cabinet", "100", "192.168.2.188", 7941, 2238, 2), True),
            (Calibration190Tests.app_path,
             ("K3 w/2M Amp", "101", "192.168.2.190", 7941, 2239, 1), False),
        ):
            with self.subTest(path=path):
                tree = ast.parse(path.read_text(encoding="utf-8"))
                keys = ("myRig", "myRig_meter_ID", "IPADDR_OF_METER",
                        "PORTNUM_OF_METER_SENDTO",
                        "WSJTX_UDP_PORT", "HIDE_POWER_INFO")
                values = {}
                for node in tree.body:
                    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                        if node.targets[0].id in keys:
                            values[node.targets[0].id] = ast.literal_eval(node.value)
                self.assertEqual(tuple(values[key] for key in keys), expected)
                cfg = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "Cfg_Mtr")
                window = next(node for node in cfg.body if isinstance(node, ast.FunctionDef) and node.name == "Cfg_Window")
                found = any(isinstance(node, ast.Attribute) and node.attr == "Cal_Temp_btn"
                            and isinstance(node.ctx, ast.Store) for node in ast.walk(window))
                self.assertEqual(found, sensor_controls)


class StartupConfigTests(unittest.TestCase):
    def test_config_directory_uses_executable_when_frozen(self):
        for path in (CalibrationCabinetTests.app_path, Calibration190Tests.app_path):
            tree = ast.parse(path.read_text(encoding="utf-8"))
            assignment = next(node for node in tree.body
                              if isinstance(node, ast.Assign)
                              and any(isinstance(target, ast.Name) and target.id == "APP_DIR"
                                      for target in node.targets))
            code = compile(ast.Module(body=[assignment], type_ignores=[]), str(path), "exec")
            for frozen in (False, True):
                with self.subTest(path=path, frozen=frozen), tempfile.TemporaryDirectory() as folder:
                    script = os.path.join(folder, "script", "app.py")
                    executable = os.path.join(folder, "executable", "app.exe")
                    ns = {"os": os, "sys": types.SimpleNamespace(frozen=frozen, executable=executable),
                          "__file__": script}
                    exec(code, ns)
                    self.assertEqual(ns["APP_DIR"], os.path.dirname(executable if frozen else script))

    def test_config_and_state_round_trip(self):
        names = ("read_last_config_path", "write_last_config_path",
                 "read_startup_config", "write_startup_config", "valid_ip_address")
        for path in (CalibrationCabinetTests.app_path, Calibration190Tests.app_path):
            with self.subTest(path=path), tempfile.TemporaryDirectory() as folder:
                ns = {"json": json, "os": os,
                      "STATE_FILE": os.path.join(folder, "state.json"),
                      "DEFAULT_CONFIG_FILE": os.path.join(folder, "default.json")}
                load_functions(Path(path), names, ns)

                self.assertTrue(ns["valid_ip_address"]("192.168.2.190"))
                for bad in ("192.168.2", "1.2.3.256", "a.b.c.d", "1.2.3.4.5", "", "1.2.3.-4"):
                    self.assertFalse(ns["valid_ip_address"](bad), bad)

                # no state file yet: fall back to the default config path
                self.assertEqual(ns["read_last_config_path"](), ns["DEFAULT_CONFIG_FILE"])

                config_file = os.path.join(folder, "station.json")
                self.assertTrue(ns["write_startup_config"](config_file, "UDP", "101", "192.168.2.190"))
                ns["write_last_config_path"](config_file)
                self.assertEqual(ns["read_last_config_path"](), config_file)
                self.assertEqual(ns["read_startup_config"](config_file),
                                 {"port": "UDP", "meter_id": "101", "meter_ip": "192.168.2.190"})

                # unreadable/missing configs load as empty; stale state falls back
                self.assertEqual(ns["read_startup_config"](os.path.join(folder, "missing.json")), {})
                ns["write_last_config_path"](os.path.join(folder, "deleted.json"))
                self.assertEqual(ns["read_last_config_path"](), ns["DEFAULT_CONFIG_FILE"])


class WindowPositionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "window.json"
        position_file = mock.patch.object(window_position, "WINDOW_POSITION_FILE", str(self.path))
        position_file.start()
        self.addCleanup(position_file.stop)
        warning = mock.patch.object(window_position.messagebox, "showwarning")
        self.warning = warning.start()
        self.addCleanup(warning.stop)
        self.namespace = {
            "json": json,
            "tkinter": types.SimpleNamespace(messagebox=mock.Mock()),
            "read_window_position": window_position.read_window_position,
            "remember_window_position": window_position.remember_window_position,
            "save_window_position": window_position.save_window_position,
        }
        load_functions(Calibration190Tests.app_path,
                       ("enable_window_drag", "configure_editor_position"), self.namespace)

    def test_round_trip_and_virtual_desktop_bounds(self):
        root = mock.Mock()
        root.winfo_vrootx.return_value = -1920
        root.winfo_vrooty.return_value = -200
        root.winfo_vrootwidth.return_value = 4000
        root.winfo_vrootheight.return_value = 1300
        root.winfo_x.return_value = -300
        root.winfo_y.return_value = 50
        root.state.return_value = "normal"
        self.assertIsNone(self.namespace["read_window_position"](root))
        self.assertTrue(self.namespace["save_window_position"](root, [0, 0]))
        self.assertEqual(self.namespace["read_window_position"](root), (-300, 50))

        for invalid in ({"x": True, "y": 2}, {"x": 2080, "y": 2},
                        {"x": -1921, "y": 2}, {"x": 1, "y": -201}, []):
            self.path.write_text(json.dumps(invalid), encoding="utf-8")
            self.assertIsNone(self.namespace["read_window_position"](root))
        self.path.write_text("{", encoding="utf-8")
        self.assertIsNone(self.namespace["read_window_position"](root))

    def test_normal_position_preserved_when_maximized_and_write_failure_reported(self):
        root = mock.Mock()
        root.state.return_value = "normal"
        root.winfo_x.return_value, root.winfo_y.return_value = 120, 230
        last_position = [0, 0]
        self.namespace["remember_window_position"](root, types.SimpleNamespace(widget=root), last_position)
        root.state.return_value = "zoomed"
        root.winfo_x.return_value, root.winfo_y.return_value = -8, -8
        self.namespace["remember_window_position"](root, types.SimpleNamespace(widget=root), last_position)
        self.assertTrue(self.namespace["save_window_position"](root, last_position))
        self.assertEqual(json.loads(self.path.read_text(encoding="utf-8")), {"x": 120, "y": 230})
        with mock.patch("builtins.open", side_effect=OSError("read-only directory")):
            self.assertFalse(self.namespace["save_window_position"](root, last_position))
        self.warning.assert_called_once()

    def test_titleless_drag_moves_real_tk_window_and_position_reloads(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        try:
            root.overrideredirect(True)
            root.geometry("250x80+120+100")
            handle = tk.Label(root, text="Radio")
            handle.pack()
            self.namespace["enable_window_drag"](root, handle)
            root.update()
            start_x, start_y = root.winfo_x(), root.winfo_y()
            last_position = [start_x, start_y]
            root.bind("<Configure>", lambda event: self.namespace["remember_window_position"](
                root, event, last_position), add="+")
            handle.event_generate("<ButtonPress-1>", x=5, y=5,
                                  rootx=start_x + 10, rooty=start_y + 10)
            handle.event_generate("<B1-Motion>", x=45, y=25,
                                  rootx=start_x + 50, rooty=start_y + 30)
            root.update()
            self.assertEqual((root.winfo_x(), root.winfo_y()), (start_x + 40, start_y + 20))
            self.assertEqual(last_position, [start_x + 40, start_y + 20])
            self.assertTrue(self.namespace["save_window_position"](root, last_position))
            self.assertEqual(self.namespace["read_window_position"](root), (start_x + 40, start_y + 20))
        finally:
            root.destroy()

    def test_window_close_saves_before_destroying_root(self):
        source = Calibration190Tests.app_path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        app = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "App")
        close = next(node for node in app.body if isinstance(node, ast.FunctionDef) and node.name == "exit_protocol")
        events = []
        root = types.SimpleNamespace(destroy=lambda: events.append("destroy"),
                                     quit=lambda: events.append("quit"))
        instance = types.SimpleNamespace(master=root, last_window_position=[0, 0],
                                         serial_rx=None, udp_meter=None, udp_rotor=None)
        namespace = {"save_window_position": lambda *_: events.append("save")}
        exec(compile(ast.Module(body=[close], type_ignores=[]), "<app close>", "exec"), namespace)
        namespace["exit_protocol"](instance)
        self.assertEqual(events, ["save", "destroy", "quit"])

    def test_startup_dialog_saves_position_on_ok_and_close(self):
        source = Calibration190Tests.app_path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        startup = next(node for node in tree.body if isinstance(node, ast.If)
                       and any(isinstance(n, ast.FunctionDef) and n.name == "com_box" for n in node.body))
        com_box = next(node for node in startup.body if isinstance(node, ast.FunctionDef) and node.name == "com_box")
        startup_path = Path(self.directory.name) / "startup-window.json"
        state_path = Path(self.directory.name) / "state.json"
        config_path = Path(self.directory.name) / "config.json"
        self.path.write_text('{"x": -300, "y": 50}', encoding="utf-8")
        observed = []
        close_with_x = [False]

        def create_dialog():
            dialog = tk.Tk()

            def interact():
                observed.append((dialog.winfo_x(), dialog.winfo_y()))
                dialog.geometry("420x215+230+160")
                dialog.update()
                if close_with_x[0]:
                    dialog.tk.eval(dialog.protocol("WM_DELETE_WINDOW"))
                else:
                    button = next(widget for widget in dialog.winfo_children()
                                  if isinstance(widget, tk.Button) and widget.cget("text") == "OK")
                    button.invoke()

            dialog.after(100, interact)
            return dialog

        self.namespace.update({
            "os": os, "STATE_FILE": str(state_path), "DEFAULT_CONFIG_FILE": str(config_path),
            "STARTUP_WINDOW_POSITION_FILE": str(startup_path),
            "tk": types.SimpleNamespace(Tk=create_dialog, StringVar=tk.StringVar, Label=tk.Label,
                                        Entry=tk.Entry, Button=tk.Button),
            "Listbox": tk.Listbox, "Scrollbar": tk.Scrollbar, "SINGLE": tk.SINGLE,
            "VERTICAL": tk.VERTICAL, "END": tk.END, "cports": types.SimpleNamespace(comports=lambda: []),
            "IPADDR_OF_METER": "192.168.2.190", "myRig_meter_ID": "101",
            "comms": None, "sys": __import__("sys"),
        })
        load_functions(Calibration190Tests.app_path,
                       ("read_last_config_path", "write_last_config_path",
                        "read_startup_config", "write_startup_config", "valid_ip_address"), self.namespace)
        exec(compile(ast.Module(body=[com_box], type_ignores=[]), "<startup dialog>", "exec"), self.namespace)
        try:
            self.assertEqual(self.namespace["com_box"](), "UDP")
            close_with_x[0] = True
            self.assertEqual(self.namespace["com_box"](), "UDP")
        except tk.TclError as error:
            if not observed:
                self.skipTest(f"Tk display is unavailable: {error}")
            raise
        self.assertEqual(observed, [(400, 100), (230, 160)])
        self.assertEqual(json.loads(startup_path.read_text(encoding="utf-8")), {"x": 230, "y": 160})
        self.assertEqual(json.loads(self.path.read_text(encoding="utf-8")), {"x": -300, "y": 50})

    def test_config_editors_restore_independent_positions_and_leave_main_close_handler(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        tree = ast.parse(Calibration190Tests.app_path.read_text(encoding="utf-8"))
        cases = (("Cfg_Mtr", "Cfg_Window", "METER_CONFIG_POSITION_FILE"),
                 ("Table_Cfg_Mtr", "Table_Cfg_Window", "METER_TABLE_POSITION_FILE"),
                 ("Cfg_Rtr", "Cfg_Rtr_Window", "ROTATOR_CONFIG_POSITION_FILE"))
        self.namespace["tk"] = tk
        root.protocol("WM_DELETE_WINDOW", lambda: None)
        main_close_handler = root.protocol("WM_DELETE_WINDOW")
        try:
            for index, (class_name, method_name, path_name) in enumerate(cases):
                with self.subTest(editor=class_name):
                    path = Path(self.directory.name) / f"{class_name}.json"
                    self.namespace[path_name] = str(path)
                    original = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                                    and node.name == class_name)
                    init = next(node for node in original.body if isinstance(node, ast.FunctionDef)
                                and node.name == "__init__")
                    editor = next(node for node in original.body if isinstance(node, ast.FunctionDef)
                                  and node.name == method_name)
                    class_node = ast.ClassDef(
                        name=class_name, bases=[ast.Attribute(value=ast.Name(id="tk", ctx=ast.Load()),
                                                             attr="Frame", ctx=ast.Load())],
                        keywords=[], body=[init], decorator_list=[])
                    exec(compile(ast.fix_missing_locations(ast.Module(body=[class_node], type_ignores=[])),
                                 "<config editor>", "exec"), self.namespace)
                    editor_class = self.namespace[class_name]
                    setattr(editor_class, method_name, lambda self: None)
                    instance = editor_class(root)
                    self.assertEqual(root.protocol("WM_DELETE_WINDOW"), main_close_handler)
                    instance.destroy()

                    setup = []
                    for statement in editor.body:
                        if isinstance(statement, ast.Assign) and any(
                                isinstance(target, ast.Attribute) for target in statement.targets):
                            break
                        setup.append(statement)
                    setup.append(ast.Return(value=ast.Name(
                        id={"Cfg_Mtr": "cfg", "Table_Cfg_Mtr": "table_cfg", "Cfg_Rtr": "rtr_cfg"}[class_name],
                        ctx=ast.Load())))
                    editor.body = setup
                    exec(compile(ast.fix_missing_locations(ast.Module(body=[editor], type_ignores=[])),
                                 "<config editor setup>", "exec"), self.namespace)
                    window = self.namespace[method_name](None)
                    x, y = 110 + index * 75, 120 + index * 50
                    window.geometry(f"1000x940+{x}+{y}")
                    window.update()
                    window.tk.eval(window.protocol("WM_DELETE_WINDOW"))
                    self.assertTrue(root.winfo_exists())
                    self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"x": x, "y": y})
                    window = self.namespace[method_name](None)
                    window.update()
                    self.assertEqual((window.winfo_x(), window.winfo_y()), (x, y))
                    window.tk.eval(window.protocol("WM_DELETE_WINDOW"))
            self.assertEqual(len(list(Path(self.directory.name).glob("Cfg*.json"))) +
                             len(list(Path(self.directory.name).glob("Table*.json"))), 3)
        finally:
            root.destroy()


class DebugOutputTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        app_dir = mock.patch.object(window_position, "APP_DIR", self.directory.name)
        app_dir.start()
        self.addCleanup(app_dir.stop)

    @unittest.skipUnless(os.name == "nt", "Windows GUI launcher")
    def test_windows_gui_launcher_runs_without_a_console(self):
        import subprocess
        import sys
        pythonw = Path(sys.executable).with_name("pythonw.exe")
        if not pythonw.is_file():
            self.skipTest("pythonw.exe is unavailable")
        with tempfile.TemporaryDirectory() as folder:
            launcher = Path(folder) / "pyRFPowerMeter.pyw"
            launcher.write_text(Calibration190Tests.app_path.with_suffix(".pyw").read_text(
                encoding="utf-8"), encoding="utf-8")
            launcher.with_suffix(".py").write_text(
                "import ctypes, json, pathlib, sys\n"
                "ctypes.windll.kernel32.GetConsoleWindow.restype = ctypes.c_void_p\n"
                "pathlib.Path(__file__).with_suffix('.json').write_text(json.dumps({"
                "'console': bool(ctypes.windll.kernel32.GetConsoleWindow()), "
                "'name': __name__, 'arg': sys.argv[1]}))\n",
                encoding="utf-8")
            completed = subprocess.run([str(pythonw), str(launcher), "test-argument"],
                                       creationflags=subprocess.DETACHED_PROCESS, timeout=10)
            self.assertEqual(completed.returncode, 0)
            result = json.loads(launcher.with_suffix(".json").read_text(encoding="utf-8"))
            self.assertEqual(result, {"console": False, "name": "__main__", "arg": "test-argument"})

    def test_streams_preserve_existing_terminal_and_keep_bounded_history(self):
        import io
        import sys
        output = debug_output.DebugOutput(limit=20)
        stdout, stderr = io.StringIO(), io.StringIO()
        with mock.patch.object(sys, "stdout", stdout), mock.patch.object(sys, "stderr", stderr):
            output.install()
            print("terminal output")
            sys.stderr.write("err")
            self.assertEqual(stdout.getvalue(), "terminal output\n")
            self.assertEqual(stderr.getvalue(), "err")
            self.assertEqual(output.snapshot()[1], "terminal output\nerr")
            print("0123456789")
            self.assertEqual(output.snapshot()[1], "terminal output\nerr0123456789\n"[-20:])

    def test_console_hiding_only_for_an_owned_windows_console(self):
        kernel = mock.Mock()
        kernel.GetConsoleWindow.return_value = 123
        user = mock.Mock()
        windll = types.SimpleNamespace(kernel32=kernel, user32=user)
        with mock.patch.object(debug_output.sys, "platform", "win32"), \
             mock.patch.object(debug_output.ctypes, "windll", windll, create=True):
            kernel.GetConsoleWindow.return_value = None
            self.assertFalse(debug_output.hide_owned_windows_console())
            kernel.GetConsoleProcessList.assert_not_called()
            kernel.GetConsoleWindow.return_value = 123
            kernel.GetConsoleProcessList.return_value = 2
            self.assertFalse(debug_output.hide_owned_windows_console())
            user.ShowWindow.assert_not_called()
            kernel.GetConsoleProcessList.return_value = 1
            self.assertTrue(debug_output.hide_owned_windows_console())
            user.ShowWindow.assert_called_once()

    def test_non_windows_console_is_untouched(self):
        with mock.patch.object(debug_output.sys, "platform", "linux"):
            self.assertFalse(debug_output.hide_owned_windows_console())

    def test_concurrent_writes_are_retained_without_corruption(self):
        import threading
        output = debug_output.DebugOutput(limit=50000)
        threads = [threading.Thread(target=lambda n=n: [output.append(f"{n}\n") for _ in range(500)])
                   for n in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        lines = output.snapshot()[1].splitlines()
        self.assertEqual(len(lines), 2000)
        for n in range(4):
            self.assertEqual(lines.count(str(n)), 500)

    def test_missing_or_failed_terminal_is_reported_in_debug_history(self):
        import sys
        output = debug_output.DebugOutput()
        failing = mock.Mock(encoding="utf-8")
        failing.write.side_effect = OSError("terminal closed")
        with mock.patch.object(sys, "stdout", None), mock.patch.object(sys, "stderr", failing):
            output.install()
            print("no terminal")
            sys.stderr.write("warning")
            sys.stderr.write("after failure")
        contents = output.snapshot()[1]
        self.assertIn("no terminal", contents)
        self.assertIn("Original stderr unavailable: terminal closed", contents)
        self.assertIn("after failure", contents)

    def test_log_window_can_close_and_reopen_without_closing_main_window(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        try:
            output = debug_output.DebugOutput()
            output.append("startup output\n")
            output.show(root)
            root.update()
            window = output._window
            text = next(widget for widget in window.winfo_children() if isinstance(widget, tk.Text))
            self.assertIn("startup output", text.get("1.0", "end"))
            window.geometry("800x400+150+140")
            root.update()
            window.tk.eval(window.protocol("WM_DELETE_WINDOW"))
            self.assertTrue(root.winfo_exists())
            self.assertIsNone(output._window)
            self.assertFalse(root.tk.call("after", "info"))
            path = Path(self.directory.name) / "pyRFPowerMeter_debug_window.json"
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"x": 150, "y": 140})
            output.append("after closing\n")
            output.show(root)
            root.update()
            self.assertEqual((output._window.winfo_x(), output._window.winfo_y()), (150, 140))
            text = next(widget for widget in output._window.winfo_children() if isinstance(widget, tk.Text))
            self.assertIn("after closing", text.get("1.0", "end"))
            output._window.geometry("800x400+170+160")
            root.update()
        finally:
            root.destroy()
        self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"x": 170, "y": 160})


if __name__ == "__main__":
    unittest.main()
