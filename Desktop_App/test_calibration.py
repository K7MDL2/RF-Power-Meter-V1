import ast
import json
import math
import os
import queue
import socket
import tempfile
import threading
import time
import tkinter as tk
import types
import typing
import unittest
from pathlib import Path
from unittest import mock
import debug_output
import meter_protocol
import legacy_meter_backup
import window_position


def load_classes(path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    classes = [node for node in tree.body if isinstance(node, ast.ClassDef)
               and node.name in ("PowerCalibration", "Power_Data")]
    namespace = {"math": math, "time": time, "tk": tk,
                 "Dict": typing.Dict, "Optional": typing.Optional, "Tuple": typing.Tuple,
                 "meter_protocol": meter_protocol, "meter_command_lock": threading.Lock(),
                 "decoder_update_seq": 0}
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

    def test_reset_progress_records_explicit_error_and_legacy_end(self):
        self.namespace.update({"myRig_meter_ID": "101", "cmd_flag": 0,
                               "cmd_progress_response": (0, "")})
        reader = self.namespace["Power_Data"]()
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        self.assertEqual(self.namespace["cmd_flag"], 1)
        reader.get_power_data("101,162,144MHz,0,0,0,0,EEPROM_WRITE_BLOCKED\r\n")
        self.assertEqual(self.namespace["cmd_flag"], 0)
        self.assertEqual(self.namespace["cmd_progress_response"], (1, "EEPROM_WRITE_BLOCKED"))
        reader.get_power_data("101,162,144MHz,0,0,0,0\r\n")
        self.assertEqual(self.namespace["cmd_progress_response"], (2, ""))
        reader.get_power_data("102,162,144MHz,0,0,0,0,EEPROM_WRITE_BLOCKED\r\n")
        self.assertEqual(self.namespace["cmd_progress_response"], (2, ""))

    def test_factory_reset_reports_error_and_times_out(self):
        namespace = self.namespace
        load_functions(self.app_path, {
            "claim_meter_command", "discard_meter_command", "finish_meter_command",
            "cancel_factory_reset", "finish_factory_reset", "poll_factory_reset", "factory_reset"
        }, namespace)
        tree = ast.parse(self.app_path.read_text(encoding="utf-8"))
        sender = next(node for node in tree.body
                      if isinstance(node, ast.ClassDef) and node.name == "Send_Mtr_Cmds")
        exec(compile(ast.Module(body=[sender], type_ignores=[]), "<meter sender>", "exec"), namespace)
        messages = []
        namespace["tkinter"] = types.SimpleNamespace(messagebox=types.SimpleNamespace(
            showerror=lambda *args: messages.append(args)))
        clock = [0.0]
        namespace.update({"cmd_flag": 0, "cmd_progress_response": (0, ""),
                          "myRig_meter_ID": "101", "meter_command_lock": threading.Lock(),
                          "meter_command_owner": None, "meter_reset_owner": None,
                          "meter_reset_claim_sequence": None,
                          "meter_command_inflight": False, "send_meter_cmd_flag": False,
                          "cmd": "", "cmd_data": "", "meter_protocol_monitor": mock.Mock(),
                          "time": types.SimpleNamespace(monotonic=lambda: clock[0])})
        namespace["meter_protocol_monitor"].is_capturing.return_value = False
        root = mock.Mock()
        button = mock.Mock()
        button.winfo_exists.return_value = True
        widget = types.SimpleNamespace(Reset_btn=button, _root=lambda: root)
        reader = namespace["Power_Data"]()

        def poll():
            arguments = root.after.call_args.args
            root.after.reset_mock()
            arguments[1](*arguments[2:])

        def transmit(expected):
            command = namespace["claim_meter_command"]()
            self.assertIsNotNone(command)
            self.assertEqual(command[0], expected)
            namespace["finish_meter_command"](command)

        namespace["factory_reset"](widget)
        self.assertTrue(root.after.called)
        with mock.patch("builtins.print") as log:
            self.assertFalse(namespace["Send_Mtr_Cmds"]().send_meter_cmd("230", "", True))
        self.assertIn("rejected", str(log.call_args).lower())
        transmit("193")
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        poll()
        reader.get_power_data("101,162,144MHz,0,0,0,0\r\n")
        poll()
        self.assertIsNotNone(namespace["meter_reset_owner"])
        transmit("194")
        poll()
        self.assertIsNotNone(namespace["meter_reset_owner"])
        reader.get_power_data("101,162,144MHz,0,0,0,0,EEPROM_WRITE_BLOCKED\r\n")
        poll()
        self.assertIn("blocked", messages[-1][1].lower())
        self.assertIn("outcome is unknown", messages[-1][1].lower())
        self.assertIsNone(namespace["meter_reset_owner"])

        previous_errors = len(messages)
        namespace["factory_reset"](widget)
        transmit("193")
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        poll()
        transmit("194")
        reader.get_power_data("101,162,144MHz,0,0,0,0\r\n")
        poll()
        self.assertEqual(len(messages), previous_errors)

        namespace["factory_reset"](widget)
        transmit("193")
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        poll()
        transmit("194")
        reader.get_power_data("101,162,144MHz,0,0,0,0,UNRECOGNIZED\r\n")
        poll()
        self.assertIn("outcome is unknown", messages[-1][1].lower())

        namespace["factory_reset"](widget)
        clock[0] += 5.0
        poll()
        self.assertIn("timed out", messages[-1][1].lower())
        self.assertIsNone(namespace["claim_meter_command"]())

        namespace["factory_reset"](widget)
        transmit("193")
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        poll()
        clock[0] += 5.0
        poll()
        self.assertIn("outcome is unknown", messages[-1][1].lower())
        self.assertIsNone(namespace["claim_meter_command"]())
        namespace["factory_reset"](widget)
        self.assertIn("still in progress", messages[-1][1].lower())
        namespace["cmd_flag"] = 0
        namespace["factory_reset"](widget)
        button.winfo_exists.return_value = False
        poll()
        self.assertIsNone(namespace["meter_reset_owner"])
        self.assertIsNone(namespace["claim_meter_command"]())

        button.winfo_exists.return_value = True
        namespace["factory_reset"](widget)
        stale = root.after.call_args.args
        self.assertTrue(namespace["cancel_factory_reset"]())
        self.assertIsNone(namespace["claim_meter_command"]())
        namespace["factory_reset"](widget)
        current_owner = namespace["meter_reset_owner"]
        stale[1](*stale[2:])
        self.assertIs(namespace["meter_reset_owner"], current_owner)
        self.assertTrue(namespace["cancel_factory_reset"]())

        namespace["factory_reset"](widget)
        transmit("193")
        reader.get_power_data("101,163,144MHz,0,0,0,0\r\n")
        poll()
        inflight = namespace["claim_meter_command"]()
        self.assertEqual(inflight[0], "194")
        clock[0] += 5.0
        poll()
        self.assertIn("outcome is unknown", messages[-1][1].lower())
        self.assertTrue(namespace["meter_command_inflight"])
        self.assertIsNone(namespace["claim_meter_command"]())
        namespace["finish_meter_command"](inflight, retry=True)
        self.assertFalse(namespace["meter_command_inflight"])
        self.assertIsNone(namespace["claim_meter_command"]())

    def test_unrecognized_meter_message_clears_previous_readings(self):
        self.namespace["myRig_meter_ID"] = "101"
        self.namespace["meter_data"] = ["101", "170", "144MHz", "10.0"]
        self.namespace["meter_data_fl"] = [101.0, 170.0, 144.0, 10.0]
        self.namespace["Power_Data"]().get_power_data("101,199,example\r\n")
        self.assertEqual(self.namespace["meter_data"], ["", "", "", ""])
        self.assertEqual(self.namespace["meter_data_fl"], [0.0, 0.0, 0.0, 0.0])

    def test_cal_power_prefs_round_trip_and_fallback(self):
        ns = {"json": json, "os": os, "DEFAULT_CAL_PREFS": {"units": "Watts", "pwr_hi": "100", "pwr_lo": "10"},
              "CAL_PREFS_FILE": ""}
        load_functions(self.app_path, {"load_cal_power_prefs", "save_cal_power_prefs"}, ns)
        with tempfile.TemporaryDirectory() as folder:
            prefs_path = os.path.join(folder, "prefs.json")
            self.assertEqual(ns["load_cal_power_prefs"](prefs_path),
                             {"units": "Watts", "pwr_hi": "100", "pwr_lo": "10"})
            ns["save_cal_power_prefs"]("dBm", "50", "40", prefs_path)
            self.assertEqual(ns["load_cal_power_prefs"](prefs_path),
                             {"units": "dBm", "pwr_hi": "50", "pwr_lo": "40"})
            Path(prefs_path).write_text("{bad json", encoding="utf-8")
            self.assertEqual(ns["load_cal_power_prefs"](prefs_path),
                             {"units": "Watts", "pwr_hi": "100", "pwr_lo": "10"})

    def test_decoder_response_uses_integers_and_rejects_incomplete_updates(self):
        names = (
            "Dis_OTRPS_Ch_flag", "Inp_Val", "PortA_Val", "PortB_Val", "PortC_Val",
            "PTT_IN_POLARITY_Val", "PTT_OUT_POLARITY_Val", "CW_KEY_OUT_POLARITY_val",
            "PORTA_IS_PTT_Val", "PORTB_IS_PTT_Val", "PORTC_IS_PTT_Val",
        )
        patterns = ("InputPort_pattern", "PortA_pattern", "PortB_pattern", "PortC_pattern")
        self.namespace["myRig_meter_ID"] = "101"
        self.namespace["decoder_update_seq"] = 0
        fields = ["101", "172", "1", "2", "3", "4", "5", "060", "255", "1", "0",
                  "1", "0", "1", "0", "1", "2"]
        reader = self.namespace["Power_Data"]()
        reader.get_power_data(",".join(fields) + "\r\n")
        expected = [1, 2, 3, 4, 5, 1, 0, 1, 0, 1, 2]
        self.assertEqual([self.namespace[name] for name in names], expected)
        self.assertTrue(all(type(self.namespace[name]) is int for name in names))
        self.assertEqual([self.namespace[name] for name in patterns], ["060", "255", "1", "0"])
        self.assertEqual(self.namespace["decoder_update_seq"], 1)

        changed_fields = fields[:]
        changed_fields[2:11] = ["9", "8", "7", "6", "5", "new", "patterns", "4", "3"]
        for invalid in (changed_fields[:-1], changed_fields[:15] + ["invalid"] + changed_fields[16:],
                        fields[:7] + ["invalid"] + fields[8:], fields[:7] + ["256"] + fields[8:]):
            with self.subTest(message=invalid), mock.patch("builtins.print") as log:
                reader.get_power_data(",".join(invalid) + "\r\n")
                self.assertIn("Invalid band decoder response", log.call_args.args[0])
                self.assertEqual([self.namespace[name] for name in names], expected)
                self.assertEqual([self.namespace[name] for name in patterns], ["060", "255", "1", "0"])
                self.assertEqual(self.namespace["decoder_update_seq"], 1)

    def test_decoder_values_initialize_both_tk_configuration_windows(self):
        root = tk.Tcl()
        tree = ast.parse(self.app_path.read_text(encoding="utf-8"))
        load_functions(self.app_path, {"format_custom_pattern"}, self.namespace)
        self.namespace.update({
            "StringVar": tk.StringVar, "IntVar": tk.IntVar,
            "Dis_OTRPS_Ch_flag": 1, "Inp_Val": 2, "PortA_Val": 1, "PortB_Val": 0, "PortC_Val": 2,
            "InputPort_pattern": "060", "PortA_pattern": "255", "PortB_pattern": "1",
            "PortC_pattern": "0", "PTT_IN_POLARITY_Val": 1, "PTT_OUT_POLARITY_Val": 0,
            "CW_KEY_OUT_POLARITY_val": 1, "PORTA_IS_PTT_Val": 0, "PORTB_IS_PTT_Val": 1,
            "PORTC_IS_PTT_Val": 2,
        })
        for class_name, method_name, variable, update in (
            ("Cfg_Mtr", "Cfg_Window", "cfg", "Update_cfg_Decoder"),
            ("Table_Cfg_Mtr", "Table_Cfg_Window", "table_cfg", "Update_table_cfg_Decoder"),
        ):
            with self.subTest(window=class_name):
                cls = next(node for node in tree.body
                           if isinstance(node, ast.ClassDef) and node.name == class_name)
                method = next(node for node in cls.body
                              if isinstance(node, ast.FunctionDef) and node.name == method_name)
                start = next(index for index, statement in enumerate(method.body)
                             if isinstance(statement, ast.Assign)
                             and any(isinstance(target, ast.Attribute) and target.attr == "CustomInp"
                                     for target in statement.targets))
                end = next(index for index, statement in enumerate(method.body[start:], start)
                           if isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call)
                           and isinstance(statement.value.func, ast.Attribute)
                           and isinstance(statement.value.func.value, ast.Attribute)
                           and statement.value.func.value.attr == "PORTC_IS_PTT_var"
                           and statement.value.func.attr == "set")
                owner = types.SimpleNamespace(**{update: lambda: None})
                self.namespace.update({"self": owner, variable: root})
                body = method.body[start:end + 1]
                exec(compile(ast.Module(body=body, type_ignores=[]), "<decoder controls>", "exec"),
                     self.namespace)
                self.assertEqual((owner.BDec_In.get(), owner.BDec_A.get(), owner.BDec_B.get(),
                                  owner.BDec_C.get()), (2, 1, 0, 2))
                self.assertEqual((owner.PTT_IN_pol.get(), owner.PORTC_IS_PTT_var.get()), (1, 2))
                self.assertEqual([owner.CustomInp.get(), owner.CustomA.get(),
                                  owner.CustomB.get(), owner.CustomC.get()],
                                 ["0x3C", "0xFF", "0x01", "0x00"])

    def test_hex_decoder_editing_and_decimal_commands_in_both_windows(self):
        root = tk.Tcl()
        tree = ast.parse(self.app_path.read_text(encoding="utf-8"))
        load_functions(self.app_path, {"parse_custom_pattern", "format_custom_pattern",
                                       "apply_decoder_globals_to_editor"}, self.namespace)
        self.namespace.update({
            "Inp_Val": 2, "PortA_Val": 2, "PortB_Val": 2, "PortC_Val": 2,
            "InputPort_pattern": "060", "PortA_pattern": "255", "PortB_pattern": "1",
            "PortC_pattern": "0", "Dis_OTRPS_Ch_flag": 0, "PTT_IN_POLARITY_Val": 0,
            "PTT_OUT_POLARITY_Val": 0, "CW_KEY_OUT_POLARITY_val": 0,
            "PORTA_IS_PTT_Val": 0, "PORTB_IS_PTT_Val": 0, "PORTC_IS_PTT_Val": 0,
            "send_meter_cmd_reliable": lambda *args: self.commands.append(args),
        })
        for class_name, update in (("Cfg_Mtr", "Update_cfg_Decoder"),
                                   ("Table_Cfg_Mtr", "Update_table_cfg_Decoder")):
            cls = next(node for node in tree.body
                       if isinstance(node, ast.ClassDef) and node.name == class_name)
            exec(compile(ast.Module(body=[cls], type_ignores=[]), "<decoder editor>", "exec"),
                 self.namespace)
            editor_class = self.namespace[class_name]
            for suffix, entry, field, mode, command in (
                ("Inp", "B_Dec_In_Entry", "CustomInp", "BDec_In", "69"),
                ("A", "B_Dec_A_Entry", "CustomA", "BDec_A", "68"),
                ("B", "B_Dec_B_Entry", "CustomB", "BDec_B", "67"),
                ("C", "B_Dec_C_Entry", "CustomC", "BDec_C", "66"),
            ):
                with self.subTest(window=class_name, port=suffix):
                    owner = types.SimpleNamespace(**{update: lambda: None})
                    for name in ("CustomInp", "CustomA", "CustomB", "CustomC"):
                        setattr(owner, name, tk.StringVar(root))
                    for name in ("BDec_In", "BDec_A", "BDec_B", "BDec_C", "Dis_OTRPS_Ch",
                                 "PTT_IN_pol", "PTT_OUT_pol", "CW_KEY_OUT_pol",
                                 "PORTA_IS_PTT_var", "PORTB_IS_PTT_var", "PORTC_IS_PTT_var"):
                        setattr(owner, name, tk.IntVar(root))
                    self.namespace["apply_decoder_globals_to_editor"](owner)
                    self.assertEqual(owner.CustomInp.get(), "0x3C")
                    setattr(owner, entry, Widget("ff"))
                    getattr(editor_class, "get_Custom" + suffix)(owner, None)
                    self.assertEqual(getattr(owner, field).get(), "0xFF")
                    getattr(owner, mode).set(2)
                    self.commands.clear()
                    getattr(editor_class, "Set_B_Dec_" + ("In" if suffix == "Inp" else suffix)
                            + "_Mode")(owner)
                    self.assertIn((command, "255"), self.commands)
                    getattr(owner, field).set("10")
                    self.commands.clear()
                    getattr(editor_class, "Set_B_Dec_" + ("In" if suffix == "Inp" else suffix)
                            + "_Mode")(owner)
                    self.assertIn((command, "16"), self.commands)
                    self.assertEqual(getattr(owner, field).get(), "0x10")
                    for invalid in ("", "0x", "0x100", "-1", "gg"):
                        getattr(owner, field).set(invalid)
                        self.commands.clear()
                        previous_errors = len(self.errors)
                        getattr(editor_class, "Set_B_Dec_" + ("In" if suffix == "Inp" else suffix)
                                + "_Mode")(owner)
                        self.assertFalse(self.commands)
                        self.assertEqual(len(self.errors), previous_errors + 1)

    def test_real_meter_configuration_calibration_controls(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        tree = ast.parse(self.app_path.read_text(encoding="utf-8"))
        cfg_class = next(node for node in tree.body
                         if isinstance(node, ast.ClassDef) and node.name == "Cfg_Mtr")
        window_method = next(node for node in cfg_class.body
                             if isinstance(node, ast.FunctionDef) and node.name == "Cfg_Window")
        for index, statement in enumerate(window_method.body):
            if (isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call)
                    and isinstance(statement.value.func, ast.Attribute)
                    and isinstance(statement.value.func.value, ast.Attribute)
                    and statement.value.func.value.attr == "Cal_Ref_btn"
                    and statement.value.func.attr == "place"):
                window_method.body = window_method.body[:index + 1]
                break
        else:
            self.fail("Calibration controls not found in configuration window")
        self.namespace.update({
            "StringVar": tk.StringVar, "LEFT": tk.LEFT,
            "METER_CONFIG_POSITION_FILE": "unused.json",
            "configure_editor_position": lambda *_: None,
            "load_cal_power_prefs": lambda *_: {"units": "dBm", "pwr_hi": "50", "pwr_lo": "40"},
            "save_cal_power_prefs": lambda *_: None,
        })
        exec(compile(ast.fix_missing_locations(ast.Module(body=[cfg_class], type_ignores=[])),
                     "<meter configuration>", "exec"), self.namespace)
        try:
            window = self.namespace["Cfg_Mtr"](root)
            dialog = window.Cal_Hi_btn.winfo_toplevel()
            try:
                self.assertEqual(window.Cal_Hi_Unit_label.cget("text"), "dBm")
                self.assertEqual(window.Cal_Lo_Unit_label.cget("text"), "dBm")
                window.Cal_Hi_btn.invoke()
                self.assertEqual(self.commands[-1], ("78", "50.0", True))
                self.assertEqual(window.Cal_Hi_btn.cget("state"), "disabled")
                self.namespace["cal_response"] = (1, "161", "144MHz", "78", ("1", "0", "2", "0"))
                deadline = time.monotonic() + 3
                while window.Cal_Hi_btn.cget("state") == "disabled" and time.monotonic() < deadline:
                    dialog.update()
                    time.sleep(0.01)
                self.assertEqual(window.Cal_Hi_btn.cget("state"), "normal")
                self.assertEqual(window.cal_points[True], (50.0, 1.0, 2.0))
                self.assertEqual(window.Cal_HiV_F_Text.cget("text"), "F:1VDC")
            finally:
                dialog.destroy()
        finally:
            root.destroy()

    def test_real_table_sensor_calibration_controls(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display is unavailable: {error}")
        root.withdraw()
        tree = ast.parse(self.app_path.read_text(encoding="utf-8"))
        table_class = next(node for node in tree.body
                           if isinstance(node, ast.ClassDef) and node.name == "Table_Cfg_Mtr")
        window_method = next(node for node in table_class.body
                             if isinstance(node, ast.FunctionDef) and node.name == "Table_Cfg_Window")
        for index, statement in enumerate(window_method.body):
            if (isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call)
                    and isinstance(statement.value.func, ast.Attribute)
                    and isinstance(statement.value.func.value, ast.Attribute)
                    and statement.value.func.value.attr == "CalV_Text"
                    and statement.value.func.attr == "place"):
                window_method.body = window_method.body[:index + 1]
                break
        else:
            self.fail("Sensor calibration controls not found in table window")
        self.namespace.update({
            "StringVar": tk.StringVar, "LEFT": tk.LEFT, "Listbox": tk.Listbox, "END": tk.END,
            "METER_TABLE_POSITION_FILE": "unused.json",
            "configure_editor_position": lambda *_: None,
        })
        exec(compile(ast.fix_missing_locations(ast.Module(body=[table_class], type_ignores=[])),
                     "<table configuration>", "exec"), self.namespace)
        try:
            window = self.namespace["Table_Cfg_Mtr"](root)
            dialog = window.Cal_Temp_btn.winfo_toplevel()
            try:
                for name in ("Cal_Temp_btn", "Cal_HVDC_btn", "Cal_V14_btn",
                             "Cal_Curr_btn", "Cal_Curr0_btn"):
                    getattr(window, name).invoke()
                self.assertEqual(self.commands, [
                    ("84", "0", True), ("88", "28.0", True), ("87", "13.6", True),
                    ("86", "10.0", True), ("85", "0.0", True),
                ])
            finally:
                dialog.destroy()
        finally:
            root.destroy()


class CalibrationCabinetTests(CalibrationCases, unittest.TestCase):
    app_path = Path(__file__).parent.parent / "Desktop_App" / "pyRFPowerMeter.py"


class MessageDispatchTests(unittest.TestCase):
    def load_method(self, class_name, method_name, namespace):
        source = Calibration190Tests.app_path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == class_name)
        method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == method_name)
        exec(compile(ast.Module(body=[method], type_ignores=[]), "<message dispatch>", "exec"), namespace)
        return namespace[method_name]

    def test_udp_and_serial_dispatch_to_power_data_instance(self):
        parser = mock.Mock()
        udp_socket = mock.Mock()
        udp_socket.recvfrom.return_value = (b"101,170,144MHz\r\n", ("127.0.0.1", 1))
        namespace = {"Power_Data": lambda: parser, "comms": None, "socket": socket,
                     "meter_protocol_monitor": meter_protocol.MeterProtocol()}
        self.load_method("UDP_Meter", "UDP_Rx", namespace)(types.SimpleNamespace(sock=udp_socket))
        parser.get_power_data.assert_called_once_with("101,170,144MHz\r\n")

        parser.reset_mock()
        port = mock.Mock()
        port.is_open = True
        port.in_waiting = 16
        port.read.return_value = b"101,170,144MHz\r\n"
        namespace.update({"restart_serial": 0,
                          "serial": types.SimpleNamespace(SerialException=OSError), "time": time})
        self.load_method("Serial_RxTx", "meter_reader", namespace)(types.SimpleNamespace(port=port))
        parser.get_power_data.assert_called_once_with("101,170,144MHz\r\n")

    def test_wsjtx_dispatches_frequency_to_command_instance(self):
        class StatusPacket:
            wsjtx_id = "station"
            de_call = "TEST"
            dial_frequency = 144000000

        class HeartBeatPacket:
            pass

        sender = mock.Mock()
        namespace = {
            "s": types.SimpleNamespace(rx_packet=lambda: (b"packet", ("127.0.0.1", 1))),
            "pywsjtx": types.SimpleNamespace(
                WSJTXPacketClassFactory=types.SimpleNamespace(from_udp_packet=lambda *_: StatusPacket()),
                HeartBeatPacket=HeartBeatPacket, StatusPacket=StatusPacket),
            "myWSJTX_ID": "station", "last_freq": "", "meter_data": ["", "", "50MHz"],
            "Send_Mtr_Cmds": lambda: sender,
        }
        self.load_method("WSJTX_Decode", "wsjt_reader", namespace)(None)
        sender.send_meter_cmd.assert_called_once_with(144, "", False)


class ProtocolGuiTests(unittest.TestCase):
    load_method = MessageDispatchTests.load_method
    def setUp(self):
        self.monitor = meter_protocol.MeterProtocol()
        self.monitor.reset("101")
        self.messages = mock.Mock()
        self.master = mock.Mock()
        self.namespace = {
            "meter_protocol": meter_protocol, "meter_protocol_monitor": self.monitor,
            "legacy_meter_backup": legacy_meter_backup, "myRig_meter_ID": "101",
            "tkinter": types.SimpleNamespace(messagebox=self.messages),
            "time": time, "comms": True, "send_meter_cmd_flag": False,
            "meter_command_lock": threading.Lock(), "meter_reset_owner": None,
            "meter_command_inflight": False,
        }

    def test_protocol_mismatch_is_reported_once_and_unknown_is_not_legacy(self):
        app = types.SimpleNamespace(master=self.master, protocol_notice=None,
                                    protocol_started_at=time.monotonic() - 10,
                                    backup_legacy_meter=mock.Mock(), serial_rx=mock.Mock(),
                                    udp_meter=None)
        check = self.load_method("App", "check_meter_protocol", self.namespace)
        app.check_meter_protocol = lambda: check(app)
        check(app)
        self.messages.askyesno.assert_not_called()
        self.messages.showwarning.assert_called_once()
        self.monitor.feed("101,170,144MHz,0\r\n")
        self.messages.askyesno.return_value = False
        check(app)
        self.assertIn("may be pre-3.0", self.messages.askyesno.call_args.args[1])
        app.backup_legacy_meter.assert_not_called()
        self.monitor.feed("101,175,2,4.0.0\r\n")
        check(app)
        check(app)
        self.messages.showerror.assert_called_once()
        self.assertIn("protocol 2", self.messages.showerror.call_args.args[1])

    def test_serial_capture_saves_complete_partial_report(self):
        self.monitor.feed("101,170,144MHz,0\r\n")
        worker = mock.Mock()
        worker.is_alive.return_value = True
        app = types.SimpleNamespace(master=self.master, serial_rx=worker,
                                    protocol_started_at=time.monotonic() - 10)
        self.messages.askyesno.return_value = True
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "legacy.json")
            self.namespace["asksaveasfilename"] = mock.Mock(return_value=path)
            begin = self.load_method("App", "backup_legacy_meter", self.namespace)
            finish = self.load_method("App", "_poll_legacy_capture", self.namespace)
            app._poll_legacy_capture = lambda *args: finish(app, *args)
            begin(app)
            worker.request_legacy_capture.assert_called_once_with(self.monitor.capture_token())
            for index in range(21):
                self.monitor.feed(f"101,150,Band{index},72.1,-.02,.5,73.2,-.03,.6\r\n")
            self.monitor.feed("101,172,1,2,3,4,5,6,7,8,9,1,0,1,0,1,0\r\n")
            finish(app, path, time.monotonic() + 1, worker)
            self.assertTrue(Path(path).exists())
            self.messages.showinfo.assert_called_once()
            self.assertFalse(self.monitor.is_capturing())

    def test_incomplete_capture_times_out_without_saving(self):
        self.monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(self.monitor.begin_capture())
        worker = mock.Mock()
        worker.is_alive.return_value = True
        app = types.SimpleNamespace(master=self.master, serial_rx=worker)
        finish = self.load_method("App", "_poll_legacy_capture", self.namespace)
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "legacy.json")
            finish(app, path, time.monotonic() - 1, worker)
            self.assertFalse(Path(path).exists())
            self.messages.showerror.assert_called_once()
            self.assertFalse(self.monitor.is_capturing())

    def test_udp_capture_uses_udp_worker_and_saves_report(self):
        self.namespace.update({"comms": None, "LEGACY_METER_LISTEN_PORT": 7940})
        self.monitor.feed("101,170,144MHz,0\r\n")
        worker = mock.Mock()
        worker.is_alive.return_value = True
        worker.legacy_sock = mock.Mock()
        app = types.SimpleNamespace(master=self.master, udp_meter=worker,
                                    protocol_started_at=time.monotonic() - 10)
        self.messages.askyesno.return_value = True
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "legacy.json")
            self.namespace["asksaveasfilename"] = mock.Mock(return_value=path)
            begin = self.load_method("App", "backup_legacy_meter", self.namespace)
            finish = self.load_method("App", "_poll_legacy_capture", self.namespace)
            app._poll_legacy_capture = lambda *args: finish(app, *args)
            begin(app)
            worker.request_legacy_capture.assert_called_once_with(self.monitor.capture_token())
            for index in range(21):
                self.monitor.feed(f"101,150,Band{index},72.1,-.02,.5,73.2,-.03,.6\r\n")
            self.monitor.feed("101,172,1,2,3,4,5,6,7,8,9,1,0,1,0,1,0\r\n")
            finish(app, path, time.monotonic() + 1, worker)
            self.assertTrue(Path(path).exists())
            self.messages.showinfo.assert_called_once()
            self.messages.showerror.assert_not_called()

    def test_udp_capture_reports_unavailable_fixed_port(self):
        self.namespace.update({"comms": None, "LEGACY_METER_LISTEN_PORT": 7940})
        worker = mock.Mock()
        worker.is_alive.return_value = True
        worker.legacy_sock = None
        worker.legacy_socket_error = "port in use"
        app = types.SimpleNamespace(master=self.master, udp_meter=worker)
        self.load_method("App", "backup_legacy_meter", self.namespace)(app)
        self.assertIn("7940", self.messages.showerror.call_args.args[1])
        self.assertIn("port in use", self.messages.showerror.call_args.args[1])
        worker.request_legacy_capture.assert_not_called()


class ConnectionOwnershipTests(unittest.TestCase):
    def setUp(self):
        import serial
        source = Calibration190Tests.app_path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        nodes = [node for node in tree.body
                 if (isinstance(node, ast.FunctionDef) and node.name in
                     ("open_udp_socket", "claim_meter_command", "discard_meter_command", "finish_meter_command"))
                 or (isinstance(node, ast.ClassDef)
                     and node.name in ("UDP_Meter", "UDP_Rotor", "Serial_RxTx"))]
        self.parser = mock.Mock()
        self.namespace = {
            "Thread": threading.Thread, "socket": socket, "serial": serial, "time": time, "queue": queue,
            "meter_protocol": meter_protocol, "meter_protocol_monitor": meter_protocol.MeterProtocol(),
            "myRig_meter_ID": "101",
            "Power_Data": lambda: self.parser, "comms": None, "ROTOR_ENABLE": 1,
            "IPADDR_OF_METER": "127.0.0.1", "IPADDR_OF_ROTOR": "127.0.0.1",
            "LEGACY_METER_LISTEN_PORT": 0,
            "send_meter_cmd_flag": False, "send_rotor_cmd_flag": False,
            "meter_command_lock": threading.Lock(), "meter_command_owner": None,
            "meter_reset_owner": None, "meter_command_inflight": False,
            "rotor_busy": False, "rotor_data": [""] * 11, "rotor_action": ["", ""],
        }
        exec(compile(ast.Module(body=nodes, type_ignores=[]), "<connection workers>", "exec"),
             self.namespace)
        app = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "App")
        methods = [node for node in app.body
                   if isinstance(node, ast.FunctionDef) and node.name in ("comm", "start_UDP_rotor")]
        exec(compile(ast.Module(body=methods, type_ignores=[]), "<connection startup>", "exec"),
             self.namespace)

    def test_udp_workers_own_independent_sockets_and_close_them(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(3)
        self.addCleanup(server.close)
        port = server.getsockname()[1]
        self.namespace["PORTNUM_OF_METER_SENDTO"] = port
        self.namespace["PORTNUM_OF_ROTOR_SENDTO"] = port
        meter = self.namespace["UDP_Meter"]()
        rotor = self.namespace["UDP_Rotor"]()
        self.assertNotEqual(meter.sock.getsockname(), rotor.sock.getsockname())
        meter.start()
        rotor.start()
        try:
            requests = {}
            for _ in range(3):
                data, peer = server.recvfrom(1024)
                requests[data] = peer
            self.assertEqual(set(requests), {b"RFPM_SUBSCRIBE", b"RFPM_KEEPALIVE", b"101,120,51,,\n"})
            server.sendto(b"101,170,144MHz\r\n", requests[b"RFPM_SUBSCRIBE"])
            server.sendto(b"RTR1-BUSY", requests[b"RFPM_KEEPALIVE"])
            deadline = time.monotonic() + 3
            while (not self.parser.get_power_data.called or not self.namespace["rotor_busy"]) and time.monotonic() < deadline:
                time.sleep(0.01)
            self.parser.get_power_data.assert_called_once_with("101,170,144MHz\r\n")
            self.assertTrue(self.namespace["rotor_busy"])
        finally:
            meter.stop()
            rotor.stop()
            meter.join(3)
            rotor.join(3)
        self.assertFalse(meter.is_alive())
        self.assertFalse(rotor.is_alive())
        self.assertEqual(meter.sock.fileno(), -1)
        self.assertEqual(rotor.sock.fileno(), -1)
        release, sender = server.recvfrom(1024)
        self.assertEqual((release, sender), (b"RFPM_RELEASE", requests[b"RFPM_KEEPALIVE"]))

    def test_socket_setup_failure_closes_socket(self):
        failed_socket = mock.Mock()
        failed_socket.bind.side_effect = OSError("bind failed")
        with mock.patch.object(socket, "socket", return_value=failed_socket):
            with self.assertRaisesRegex(OSError, "bind failed"):
                self.namespace["open_udp_socket"]()
        failed_socket.close.assert_called_once_with()

    def test_serial_worker_owns_port_and_can_reopen_it(self):
        serial = self.namespace["serial"]
        port = serial.serial_for_url("loop://", timeout=1, do_not_open=True)
        self.addCleanup(port.close)
        self.namespace.update({
            "port_name": "loop://", "restart_serial": 0, "comms": True,
            "send_meter_cmd_flag": True, "cmd": "60", "cmd_data": "",
            "myRig_meter_ID": "101",
        })
        worker = self.namespace["Serial_RxTx"](port)
        self.assertIs(worker.port, port)
        self.assertTrue(port.is_open)
        worker.ser_meter_cmd()
        worker.meter_reader()
        self.parser.get_power_data.assert_called_once_with("101,120,60,,\n")
        self.assertFalse(self.namespace["send_meter_cmd_flag"])
        worker.stop()
        self.assertFalse(port.is_open)
        retry = self.namespace["Serial_RxTx"](port)
        self.assertTrue(port.is_open)
        retry.stop()
        self.assertFalse(port.is_open)

    def test_serial_failure_retries_only_unowned_command_without_replacing_newer_work(self):
        serial = self.namespace["serial"]
        port = mock.Mock()
        port.is_open = True
        self.namespace.update({"port_name": "mock", "comms": True, "cmd": "60",
                               "cmd_data": "", "send_meter_cmd_flag": True})
        worker = self.namespace["Serial_RxTx"](port)
        port.write.side_effect = serial.SerialException("disconnected")
        worker.ser_meter_cmd()
        self.assertTrue(self.namespace["send_meter_cmd_flag"])
        self.assertFalse(self.namespace["meter_command_inflight"])

        def enqueue_newer(_request):
            self.namespace.update({"cmd": "61", "send_meter_cmd_flag": True})
            raise serial.SerialException("disconnected")

        port.write.side_effect = enqueue_newer
        worker.ser_meter_cmd()
        self.assertEqual(self.namespace["cmd"], "61")
        self.assertTrue(self.namespace["send_meter_cmd_flag"])

        self.namespace.update({"cmd": "194", "meter_command_owner": object()})
        port.write.side_effect = serial.SerialException("disconnected")
        worker.ser_meter_cmd()
        self.assertFalse(self.namespace["send_meter_cmd_flag"])
        self.assertFalse(self.namespace["meter_command_inflight"])

    def test_short_serial_write_is_reported_without_retry(self):
        port = mock.Mock()
        port.is_open = True
        port.write.return_value = 1
        self.namespace.update({"port_name": "mock", "comms": True, "cmd": "60",
                               "cmd_data": "", "send_meter_cmd_flag": True})
        worker = self.namespace["Serial_RxTx"](port)
        with mock.patch("builtins.print") as log:
            worker.ser_meter_cmd()
        self.assertIn("short serial write", str(log.call_args_list).lower())
        self.assertFalse(self.namespace["send_meter_cmd_flag"])
        self.assertFalse(self.namespace["meter_command_inflight"])

    def test_udp_failure_releases_claim(self):
        self.namespace.update({"cmd": "194", "cmd_data": "", "send_meter_cmd_flag": True,
                               "meter_command_owner": object(), "PORTNUM_OF_METER_SENDTO": 7941})
        sock = mock.Mock()
        sock.sendto.side_effect = OSError("network unavailable")
        worker = self.namespace["UDP_Meter"].__new__(self.namespace["UDP_Meter"])
        worker.sock = sock
        worker.maintenance_commands = queue.Queue()
        worker.UDP_Tx()
        self.assertFalse(self.namespace["send_meter_cmd_flag"])
        self.assertFalse(self.namespace["meter_command_inflight"])

    def test_udp_capture_receives_legacy_fixed_port_reports(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(2)
        self.addCleanup(server.close)
        self.namespace["PORTNUM_OF_METER_SENDTO"] = server.getsockname()[1]
        monitor = self.namespace["meter_protocol_monitor"]
        monitor.reset("101")
        worker = self.namespace["UDP_Meter"]()
        self.addCleanup(worker.sock.close)
        self.addCleanup(worker.legacy_sock.close)
        destination = ("127.0.0.1", worker.legacy_sock.getsockname()[1])
        server.sendto(b"101,170,144MHz,0\r\n", destination)
        worker.UDP_Rx_legacy()
        self.assertTrue(monitor.begin_capture())
        worker.request_legacy_capture(monitor.capture_token())
        worker.UDP_Tx()
        self.assertEqual(server.recvfrom(1024)[0], b"101,120,252,,\n")
        for index in range(21):
            server.sendto(f"101,150,Band{index},72.1,-.02,.5,73.2,-.03,.6\r\n".encode(), destination)
        worker.UDP_Rx_legacy()
        worker.UDP_Tx()
        self.assertEqual(server.recvfrom(1024)[0], b"101,120,60,,\n")
        server.sendto(b"101,172,1,2,3,4,5,6,7,8,9,1,0,1,0,1,0\r\n", destination)
        worker.UDP_Rx_legacy()
        report = monitor.capture_result()
        self.assertEqual(len(report["calibration_rows"]), 21)
        self.assertEqual(len(report["decoder_report"]), 15)

    def test_udp_capture_send_failure_and_stale_commands_do_not_retry(self):
        monitor = self.namespace["meter_protocol_monitor"]
        monitor.reset("101")
        monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(monitor.begin_capture())
        worker = self.namespace["UDP_Meter"]()
        self.addCleanup(worker.sock.close)
        self.addCleanup(worker.legacy_sock.close)
        worker.request_legacy_capture(monitor.capture_token())
        worker.sock.close()
        self.namespace["PORTNUM_OF_METER_SENDTO"] = 7941
        worker.UDP_Tx()
        worker.UDP_Tx()
        with self.assertRaisesRegex(ValueError, "UDP command failed"):
            monitor.capture_result()
        monitor.end_capture()
        self.assertTrue(monitor.begin_capture())
        worker.UDP_Tx()
        self.assertIsNone(monitor.capture_result())

    def test_capture_commands_are_not_replayed_after_failure_or_new_capture(self):
        serial = self.namespace["serial"]
        port = serial.serial_for_url("loop://", timeout=1, do_not_open=True)
        self.addCleanup(port.close)
        self.namespace.update({"port_name": "loop://", "comms": True})
        monitor = self.namespace["meter_protocol_monitor"]
        monitor.reset("101")
        monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(monitor.begin_capture())
        worker = self.namespace["Serial_RxTx"](port)
        worker.request_legacy_capture(monitor.capture_token())
        monitor.fail_capture("Cancelled")
        monitor.end_capture()
        self.assertTrue(monitor.begin_capture())
        worker.ser_meter_cmd()
        worker.ser_meter_cmd()
        self.assertEqual(port.in_waiting, 0)
        worker.request_legacy_capture(monitor.capture_token())
        worker.ser_meter_cmd()
        worker.ser_meter_cmd()
        self.assertEqual(port.read(port.in_waiting), b"101,120,252,,\n101,120,60,,\n")
        worker.stop()

    def test_short_capture_write_fails_and_does_not_send_second_command(self):
        port = mock.Mock()
        port.is_open = True
        port.write.return_value = 1
        self.namespace.update({"port_name": "mock", "comms": True})
        monitor = self.namespace["meter_protocol_monitor"]
        monitor.reset("101")
        monitor.feed("101,170,144MHz,0\r\n")
        self.assertTrue(monitor.begin_capture())
        worker = self.namespace["Serial_RxTx"](port)
        worker.request_legacy_capture(monitor.capture_token())
        worker.ser_meter_cmd()
        worker.ser_meter_cmd()
        with self.assertRaisesRegex(ValueError, "short serial write"):
            monitor.capture_result()
        port.write.assert_called_once()

    def test_udp_start_is_idempotent_and_start_failures_close_socket(self):
        worker = mock.Mock()
        worker.is_alive.return_value = True
        factory = mock.Mock(return_value=worker)
        app = types.SimpleNamespace(udp_meter=None, start_UDP_rotor=mock.Mock())
        self.namespace.update({"UDP_Meter": factory, "ROTOR_ENABLE": 0})
        self.namespace["comm"](app)
        self.namespace["comm"](app)
        factory.assert_called_once_with()
        worker.start.assert_called_once_with()

        for method, worker_name in (("comm", "UDP_Meter"), ("start_UDP_rotor", "UDP_Rotor")):
            with self.subTest(worker=worker_name):
                failed = mock.Mock()
                failed.start.side_effect = RuntimeError("thread start failed")
                self.namespace[worker_name] = mock.Mock(return_value=failed)
                instance = types.SimpleNamespace(udp_meter=None, udp_rotor=None,
                                                 start_UDP_rotor=mock.Mock())
                with self.assertRaisesRegex(RuntimeError, "thread start failed"):
                    self.namespace[method](instance)
                failed.sock.close.assert_called_once_with()
                self.assertIsNone(instance.udp_meter if worker_name == "UDP_Meter" else instance.udp_rotor)

    def test_serial_start_failure_closes_port_and_resets_state(self):
        worker = mock.Mock()
        worker.start.side_effect = RuntimeError("thread start failed")
        app = types.SimpleNamespace(QUIT=mock.Mock(), serial_rx=None)
        self.namespace.update({"ser": object(), "comms": False, "Serial_RxTx": mock.Mock(return_value=worker)})
        with self.assertRaisesRegex(RuntimeError, "thread start failed"):
            self.namespace["comm"](app)
        worker.stop.assert_called_once_with()
        self.assertIsNone(app.serial_rx)
        self.assertFalse(self.namespace["comms"])

    def test_missing_serial_port_or_worker_is_reported(self):
        error = mock.Mock()
        self.namespace["tkinter"] = types.SimpleNamespace(
            messagebox=types.SimpleNamespace(showerror=error))
        app = types.SimpleNamespace(QUIT=mock.Mock(), serial_rx=None)
        self.namespace.update({"ser": None, "comms": False})
        self.namespace["comm"](app)
        error.assert_called_with("Serial communication", "Serial port is unavailable.")
        self.assertFalse(self.namespace["comms"])
        self.namespace["comms"] = True
        self.namespace["comm"](app)
        error.assert_called_with("Serial communication", "Serial worker is unavailable.")
        self.assertFalse(self.namespace["comms"])


class ConfigurationTests(unittest.TestCase):
    def test_linux_rpi_and_windows_usb_serial_port_filter(self):
        ns = {}
        load_functions(Calibration190Tests.app_path, {"is_usb_serial_port"}, ns)
        is_usb = ns["is_usb_serial_port"]
        # Linux / Raspberry Pi OS Teensy CDC, USB-serial adapters, and by-id symlinks
        self.assertTrue(is_usb(("/dev/ttyACM0", "USB Serial", "USB VID:PID=16C0:048C")))
        self.assertTrue(is_usb(("/dev/ttyUSB0", "FT232R USB UART", "USB VID:PID=0403:6001")))
        self.assertTrue(is_usb(("/dev/serial/by-id/usb-Teensyduino_USB_Serial-if00", "", "")))
        # Reject Raspberry Pi built-in UARTs and non-USB /dev/ttyS* ports
        self.assertFalse(is_usb(("/dev/ttyAMA0", "ttyAMA0", "fe201000.serial")))
        self.assertFalse(is_usb(("/dev/ttyS0", "ttyS0", "pnp0501")))
        # Windows USB vs motherboard COM ports
        self.assertTrue(is_usb(("COM36", "USB Serial Device (COM36)", "USB VID:PID=16C0:048C")))
        self.assertFalse(is_usb(("COM1", "Communications Port (COM1)", "ACPI\\PNP0501")))

        # pyserial ListPortInfo objects have __getitem__ and attributes, but NO __len__
        class FakeListPortInfo:
            def __init__(self, device, description, hwid):
                self.device = device
                self.description = description
                self.hwid = hwid

            def __getitem__(self, index):
                return (self.device, self.description, self.hwid)[index]

        self.assertTrue(is_usb(FakeListPortInfo("/dev/ttyACM0", "USB Serial", "USB VID:PID=16C0:048C")))
        self.assertFalse(is_usb(FakeListPortInfo("/dev/ttyS0", "n/a", "n/a")))
        self.assertTrue(is_usb(FakeListPortInfo("COM36", "USB Serial Device (COM36)", "USB VID:PID=16C0:048C")))

    def test_instance_defaults_and_sensor_controls(self):
        import station_profiles
        path = Calibration190Tests.app_path
        tree = ast.parse(path.read_text(encoding="utf-8"))
        keys = ("myRig", "myRig_meter_ID", "IPADDR_OF_METER",
                "PORTNUM_OF_METER_SENDTO",
                "WSJTX_UDP_PORT", "HIDE_POWER_INFO")
        values = {}
        for node in tree.body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                if node.targets[0].id in keys:
                    values[node.targets[0].id] = ast.literal_eval(node.value)
        self.assertEqual(tuple(values[key] for key in keys),
                         ("K3 w/2M Amp", "101", "192.168.2.190", 7941, 2239, 1))
        self.assertEqual(station_profiles.SAMPLE_PROFILES["cabinet_188.json"]["meter_id"], "100")
        self.assertEqual(station_profiles.SAMPLE_PROFILES["cabinet_188.json"]["meter_ip"], "192.168.2.188")
        self.assertEqual(station_profiles.SAMPLE_PROFILES["cabinet_188.json"]["hide_power_info"], 2)
        self.assertEqual(station_profiles.SAMPLE_PROFILES["cabinet_188.json"]["wsjtx_port"], 2238)
        self.assertEqual(station_profiles.SAMPLE_PROFILES["k3_2m_190.json"]["meter_id"], "101")
        self.assertEqual(station_profiles.SAMPLE_PROFILES["k3_2m_190.json"]["meter_ip"], "192.168.2.190")
        self.assertEqual(station_profiles.SAMPLE_PROFILES["k3_2m_190.json"]["hide_power_info"], 1)
        self.assertEqual(station_profiles.SAMPLE_PROFILES["k3_2m_190.json"]["wsjtx_port"], 2239)


class StartupConfigTests(unittest.TestCase):
    load_method = MessageDispatchTests.load_method

    def test_apply_station_profile_restarts_connection_with_selected_identity(self):
        manager = mock.Mock()
        monitor = mock.Mock()
        old_udp = mock.Mock()
        old_udp.is_alive.return_value = True
        old_serial = mock.Mock()
        old_serial.is_alive.return_value = False
        old_rotor = mock.Mock()
        old_rotor.is_alive.return_value = False
        app = types.SimpleNamespace(
            udp_meter=old_udp, serial_rx=old_serial, udp_rotor=old_rotor,
            master=mock.Mock(), comm=mock.Mock())
        namespace = {"station_profiles": types.SimpleNamespace(open_profile_manager=manager),
                     "APP_DIR": "app", "ACTIVE_PROFILE_PATH": None,
                     "current_station_profile": lambda: {},
                     "meter_protocol_monitor": monitor, "myRig_meter_ID": "100",
                     "myTitle": "Cabinet", "myRig": "Cabinet",
                     "apply_station_profile": mock.Mock(), "discard_meter_command": mock.Mock(),
                     "meter_data": ["101", "170"], "meter_data_fl": [101, 170]}
        self.load_method("App", "open_station_profiles", namespace)(app)
        apply_live = manager.call_args.kwargs["on_apply"]
        apply_live({"port": "UDP"}, "cabinet.json")
        old_udp.stop.assert_called_once()
        old_udp.join.assert_called_once()
        monitor.reset.assert_called_once_with("100")
        self.assertIsNone(namespace["comms"])
        self.assertEqual(namespace["meter_data"], ["", ""])
        self.assertEqual(namespace["meter_data_fl"], [0, 0])
        namespace["discard_meter_command"].assert_called_once()
        app.comm.assert_called_once()

    def test_apply_station_profile_opens_selected_serial_port(self):
        manager = mock.Mock()
        port = mock.Mock()
        app = types.SimpleNamespace(
            udp_meter=None, serial_rx=None, udp_rotor=None,
            master=mock.Mock(), comm=mock.Mock())
        namespace = {"station_profiles": types.SimpleNamespace(open_profile_manager=manager),
                     "APP_DIR": "app", "ACTIVE_PROFILE_PATH": None,
                     "current_station_profile": lambda: {},
                     "meter_protocol_monitor": mock.Mock(), "myRig_meter_ID": "100",
                     "myTitle": "Cabinet", "myRig": "Cabinet",
                     "apply_station_profile": mock.Mock(), "discard_meter_command": mock.Mock(),
                     "meter_data": [], "meter_data_fl": [],
                     "serial": types.SimpleNamespace(Serial=mock.Mock(return_value=port),
                                                     SerialException=OSError)}
        self.load_method("App", "open_station_profiles", namespace)(app)
        manager.call_args.kwargs["on_apply"]({"port": "COM61"}, "cabinet.json")
        namespace["serial"].Serial.assert_called_once_with(port="COM61", baudrate=115200, timeout=1)
        port.close.assert_called_once()
        self.assertFalse(namespace["comms"])
        self.assertIs(namespace["ser"], port)
        app.comm.assert_called_once()

    def test_change_meter_id_sends_command_before_switching_local_id(self):
        sent = []
        monitor = mock.Mock()
        master = mock.Mock()
        showinfo = mock.Mock()
        showerror = mock.Mock()
        namespace = {
            "tk": tk,
            "tkinter": types.SimpleNamespace(
                simpledialog=types.SimpleNamespace(askinteger=mock.Mock(return_value=100)),
                messagebox=types.SimpleNamespace(showinfo=showinfo, showerror=showerror),
            ),
            "meter_data": ["101", "170"],
            "meter_data_fl": [101, 170],
            "myRig_meter_ID": "101",
            "myRig": "Cabinet",
            "port_name": "UDP",
            "myTitle": "",
            "meter_protocol_monitor": monitor,
            "wait_meter_command_idle": mock.Mock(return_value=True),
        }

        def fake_send(code, data, timeout=1.0):
            # Must still target the old meter ID when sending cmd 50
            sent.append((namespace["myRig_meter_ID"], code, data))
            return True

        namespace["send_meter_cmd_reliable"] = fake_send
        editor = types.SimpleNamespace(cfg_win=None, master=master)
        self.load_method("Cfg_Mtr", "Change_MeterID", namespace)(editor)

        self.assertEqual(sent, [("101", "50", "100")])
        self.assertEqual(namespace["myRig_meter_ID"], "100")
        monitor.reset.assert_called_once_with("100")
        self.assertEqual(namespace["meter_data"], ["", ""])
        master.title.assert_called_once()
        showinfo.assert_called_once()
        showerror.assert_not_called()

        # Failed send must not switch local meter ID
        namespace["send_meter_cmd_reliable"] = lambda *a, **kw: False
        namespace["tkinter"].simpledialog.askinteger.return_value = 105
        self.load_method("Cfg_Mtr", "Change_MeterID", namespace)(editor)
        self.assertEqual(namespace["myRig_meter_ID"], "100")
        showerror.assert_called_once()

        # Cancelled prompt must be a no-op
        namespace["tkinter"].simpledialog.askinteger.return_value = None
        self.load_method("Cfg_Mtr", "Change_MeterID", namespace)(editor)
        self.assertEqual(namespace["myRig_meter_ID"], "100")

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

                with open(config_file, "w", encoding="utf-8") as stream:
                    json.dump({"profile_name": "Cabinet", "wsjtx_port": 2238,
                               "rotor_enable": False}, stream)
                self.assertTrue(ns["write_startup_config"](config_file, "COM61", "100", "192.168.2.188"))
                self.assertEqual(ns["read_startup_config"](config_file),
                                 {"profile_name": "Cabinet", "wsjtx_port": 2238,
                                  "rotor_enable": False, "port": "COM61", "meter_id": "100",
                                  "meter_ip": "192.168.2.188"})
                with open(config_file, "w", encoding="utf-8") as stream:
                    stream.write("{broken")
                self.assertFalse(ns["write_startup_config"](config_file, "UDP", "100", "192.168.2.188"))
                with open(config_file, encoding="utf-8") as stream:
                    self.assertEqual(stream.read(), "{broken")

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
                       ("enable_window_drag", "configure_editor_position", "is_usb_serial_port"), self.namespace)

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
        namespace = {"save_window_position": lambda *_: events.append("save"),
                     "cancel_factory_reset": lambda: False}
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

    def test_startup_dialog_reports_port_disappearing_during_selection(self):
        source = Calibration190Tests.app_path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        startup = next(node for node in tree.body if isinstance(node, ast.If)
                       and any(isinstance(n, ast.FunctionDef) and n.name == "com_box" for n in node.body))
        functions = [node for node in startup.body if isinstance(node, ast.FunctionDef)
                     and node.name in ("com_box", "ask_for_input")]
        calls = []

        def create_dialog():
            dialog = tk.Tk()

            def interact():
                port_list = next(widget for widget in dialog.winfo_children()
                                 if isinstance(widget, tk.Listbox) and widget.cget("width") == 12)
                port_list.selection_clear(0, tk.END)
                port_list.selection_set(1)
                port_list.event_generate("<ButtonRelease-1>", x=5, y=5)
                calls.append((self.namespace["tkinter"].messagebox.showerror.call_args,
                              self.namespace["comms"], port_list.curselection()))
                button = next(widget for widget in dialog.winfo_children()
                              if isinstance(widget, tk.Button) and widget.cget("text") == "OK")
                button.invoke()

            dialog.after(100, interact)
            return dialog

        folder = Path(self.directory.name)
        self.namespace.update({
            "os": os, "STATE_FILE": str(folder / "state.json"),
            "DEFAULT_CONFIG_FILE": str(folder / "config.json"),
            "STARTUP_WINDOW_POSITION_FILE": str(folder / "startup.json"),
            "tk": types.SimpleNamespace(Tk=create_dialog, StringVar=tk.StringVar, Label=tk.Label,
                                        Entry=tk.Entry, Button=tk.Button),
            "Listbox": tk.Listbox, "Scrollbar": tk.Scrollbar, "SINGLE": tk.SINGLE,
            "VERTICAL": tk.VERTICAL, "END": tk.END,
            "cports": types.SimpleNamespace(comports=mock.Mock()),
            "IPADDR_OF_METER": "192.168.2.190", "myRig_meter_ID": "101",
            "comms": None, "sys": __import__("sys"),
        })
        load_functions(Calibration190Tests.app_path,
                       ("read_last_config_path", "write_last_config_path",
                        "read_startup_config", "write_startup_config", "valid_ip_address"), self.namespace)
        exec(compile(ast.Module(body=functions, type_ignores=[]), "<startup dialog>", "exec"),
             self.namespace)
        for updated_ports in ([], [("COM12", "USB Serial", "other-hwid")]):
            with self.subTest(updated_ports=updated_ports):
                calls.clear()
                self.namespace["comms"] = None
                self.namespace["tkinter"].messagebox.showerror.reset_mock()
                self.namespace["cports"].comports.side_effect = [
                    [("COM11", "USB Serial", "hwid")], updated_ports]
                try:
                    self.assertEqual(self.namespace["com_box"](), "UDP")
                except tk.TclError as error:
                    if not calls:
                        self.skipTest(f"Tk display is unavailable: {error}")
                    raise
                self.assertEqual(len(calls), 1)
                error_call, comms, selection = calls[0]
                self.assertIn("available ports changed", error_call.args[1])
                self.assertIsNone(comms)
                self.assertEqual(selection, (0,))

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
