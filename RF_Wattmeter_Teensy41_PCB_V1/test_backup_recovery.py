import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_power_sampling import firmware_function

ROOT = Path(__file__).resolve().parent.parent


class RecoveryJournalTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("gcc") and shutil.which("ld"), "gcc and ld are required for flash guard tests")
    def test_recovery_flash_guard_rejects_overlap(self):
        guard = ROOT / "RFPM_Recovery" / "rfpm_teensy41_flash_guard.ld"
        with tempfile.TemporaryDirectory() as folder:
            obj, output = Path(folder) / "empty.o", Path(folder) / "linked.o"
            subprocess.run(["gcc", "-x", "c", "-c", "-o", str(obj), "-"],
                           input="", text=True, check=True)
            for length, expected in ((0x740000, 0), (0x740001, 1)):
                with self.subTest(length=length):
                    result = subprocess.run(
                        ["ld", "-r", "-T", str(guard), f"--defsym=_flashimagelen={length}",
                         str(obj), "-o", str(output)], capture_output=True, text=True)
                    if expected == 0:
                        self.assertEqual(result.returncode, 0, result.stderr)
                    else:
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn("Firmware overlaps the RFPM recovery image or journal regions",
                                      result.stderr)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for storage range tests")
    def test_recovery_storage_rejects_program_flash_overlap(self):
        roots = []
        if os.environ.get("LOCALAPPDATA"):
            roots.append(Path(os.environ["LOCALAPPDATA"]) / "Arduino15")
        roots.append(Path.home() / ".arduino15")
        sources = []
        for root in roots:
            sources.extend((root / "packages" / "teensy" / "hardware" / "avr").glob(
                "*/libraries/LittleFS/src"))
        if not sources:
            self.skipTest("the Teensy LittleFS source is not installed")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "Arduino.h").write_text("", encoding="ascii")
            for offset, valid in (("0x73f000", False), ("0x740000", True),
                                  ("0x7bf000", True), ("0x7c0000", False)):
                with self.subTest(offset=offset):
                    source = (f'#include "RFPM_RecoveryStorage.h"\n'
                              f'RFPM_RecoveryStorageArea<{offset}, 4096, 1> storage;\n')
                    result = subprocess.run(
                        ["g++", "-std=c++11", "-DARDUINO_TEENSY41", "-fsyntax-only",
                         "-I", str(path), "-I", str(sorted(sources)[-1]),
                         "-I", str(ROOT / "RFPM_Recovery" / "src"), "-x", "c++", "-"],
                        input=source, text=True, capture_output=True)
                    if valid:
                        self.assertEqual(result.returncode, 0, result.stderr)
                    else:
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn("Recovery storage", result.stderr)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for recovery status tests")
    def test_read_only_recovery_status_protocol(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("status.exe" if os.name == "nt" else "status")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_recovery_status.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for restore image validation tests")
    def test_restore_image_rejects_known_structural_hazards(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("validation.exe" if os.name == "nt" else "validation")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_restore_validation.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for meter interlock tests")
    def test_meter_interlock_in_actual_ptt_and_decoder_paths(self):
        source = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                  "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
        functions = [firmware_function(source, name) for name in (
            "meter_force_outputs_off", "meter_inhibit_outputs", "meter_eeprom_write_rejected",
            "meter_recovery_image_valid", "meter_initialize_recovery",
            "meter_output_allowed",
            "PTT_pin_isr", "PTT_band_input_invalid", "PTT_seq_timer_handler",
            "PTT_reevaluate", "Band_Decode_A_Output", "Band_Decode_B_Output",
            "Band_Decode_C_Output")]
        setup = firmware_function(source, "setup")
        for pin in ("PTT_OUT", "PTT_OUT2", "CW_KEY_OUT",
                    *(f"BAND_DEC_{port}_{bit}" for port, count in (("A", 8), ("B", 8), ("C", 3))
                      for bit in range(count))):
            self.assertLess(setup.index("meter_force_outputs_off()"), setup.index(f"pinMode({pin}, OUTPUT)"))
        self.assertLess(setup.index("meter_initialize_recovery()"), setup.index("EEPROM_Init_Write()"))
        self.assertIn("if (meter_output_allowed() && (meter_config.read(0) != 'G' || RESET_EEPROM == 1))", setup)
        loop = firmware_function(source, "loop")
        for gated_call in ("OTRSP()", "Band_Decoder()", "adRead()", "nexLoop(nex_listen_list)",
                           "meter_snapshot.step("):
            position = loop.index(gated_call)
            self.assertIn("meter_output_allowed()", loop[max(0, position - 180):position])
        parser = firmware_function(source, "get_remote_cmd")
        self.assertLess(parser.index("if (!meter_output_allowed())"), parser.index("meter_update_setting("))
        self.assertNotIn("meter_eeprom.update(", parser)
        for guarded in ("CW_KEY_OUT_OTRSP", "PTT_OTRSP", "PTT_pin_isr",
                        "PTT_seq_timer_handler", "PTT_reevaluate", "get_remote_cmd",
                        "Band_Decode_A_Output", "Band_Decode_B_Output", "Band_Decode_C_Output"):
            body = firmware_function(source, guarded)
            self.assertIn("defined(RFPM_METER_FILE_CONFIG)", body, guarded)
            self.assertIn("meter_output_allowed()", body, guarded)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_functions.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("interlock.exe" if os.name == "nt" else "interlock")
            subprocess.run(
                ["g++", "-std=c++11", "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_interlock.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for rotor interlock tests")
    def test_rotator_interlock_in_actual_startup_and_relay_paths(self):
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        main = (sketch / "Rotor-Controller-UDP-Server.ino").read_text(encoding="utf-8")
        handler = (sketch / "Rotor-Controller-UDP-Server-RotorHandler.ino").read_text(encoding="utf-8")
        functions = [firmware_function(main, name) for name in
                     ("rotor_recovery_image_valid", "rotor_motion_allowed",
                      "rotor_eeprom_write_rejected")]
        functions += [firmware_function(handler, name) for name in (
            "rotor_ac_power_on", "rotor_relays_ready", "leftFast", "leftSlow",
            "rightFast", "rightSlow", "allOff", "send_pin_Status", "init_relay_state",
            "set_pins", "get_remote_cmd")]
        functions += [firmware_function(main, name) for name in ("setup", "loop")]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "rotator_functions.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("interlock.exe" if os.name == "nt" else "interlock")
            subprocess.run(
                ["g++", "-std=c++11", "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_interlock.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for rotator motion tests")
    def test_rotator_fast_motion_and_stop_checks(self):
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        handler = (sketch / "Rotor-Controller-UDP-Server-RotorHandler.ino").read_text(encoding="utf-8")
        functions = [firmware_function(handler, name) for name in
                     ("stall_detect", "move_CW", "move_CCW")]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "rotator_motion.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("motion.exe" if os.name == "nt" else "motion")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(path),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_motion.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for file-backed rotator tests")
    def test_rotator_file_config_boot_and_saves(self):
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        main = (sketch / "Rotor-Controller-UDP-Server.ino").read_text(encoding="utf-8")
        handler = (sketch / "Rotor-Controller-UDP-Server-RotorHandler.ino").read_text(encoding="utf-8")
        functions = [firmware_function(main, name) for name in (
            "rotor_config_valid", "rotor_encode_config", "rotor_apply_config",
            "rotor_save_file_config", "rotor_motion_allowed")]
        functions += [firmware_function(handler, name) for name in (
            "set_pins", "init_relay_state", "set_EE_Vars", "get_EE_Vars", "get_remote_cmd")]
        functions.append(firmware_function(main, "setup"))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "rotator_file_functions.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("rotator-file.exe" if os.name == "nt" else "rotator-file")
            subprocess.run(
                ["g++", "-std=c++11",
                 "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_file_config.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for restore transaction tests")
    def test_restore_transaction_stays_pending_until_verified(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("restore.exe" if os.name == "nt" else "restore")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_eeprom_restore.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for snapshot protocol tests")
    def test_meter_snapshot_protocol(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("snapshot.exe" if os.name == "nt" else "snapshot")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 "-I", str(ROOT / "RF_Wattmeter_Teensy41_PCB_V1"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_snapshot.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_meter_eeprom_access_uses_tracked_writes(self):
        sketch = ROOT / "RF_Wattmeter_Teensy41_PCB_V1"
        for path in sketch.iterdir():
            if path.suffix not in (".ino", ".h", ".cpp"):
                continue
            source = path.read_text(encoding="utf-8")
            source = re.sub(r"/\*.*?\*/|//[^\n]*", "", source, flags=re.DOTALL)
            for name, allowed in (("EEPROM", {"read", "get", "length"}),
                                  ("meter_config", {"read", "get", "length", "clear", "load_from"})):
                direct_methods = set(re.findall(rf"\b{name}\s*\.\s*(\w+)\s*\(", source))
                self.assertLessEqual(direct_methods, allowed, str(path))
            self.assertNotRegex(source, r"\bEEPROM\s*\[")
            self.assertNotRegex(source, r"\beeprom_(?:write|update)\w*\s*\(")

    def test_rotator_eeprom_access_uses_tracked_writes(self):
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        for path in sketch.iterdir():
            if path.suffix not in (".ino", ".h", ".cpp"):
                continue
            source = path.read_text(encoding="utf-8")
            source = re.sub(r"/\*.*?\*/|//[^\n]*", "", source, flags=re.DOTALL)
            direct_methods = set(re.findall(r"\bEEPROM\s*\.\s*(\w+)\s*\(", source))
            self.assertLessEqual(direct_methods, {"read", "get", "length"}, str(path))
            self.assertNotRegex(source, r"\bEEPROM\s*\[")
            self.assertNotRegex(source, r"\beeprom_(?:write|update)\w*\s*\(")

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for rotor tracked-write tests")
    def test_rotator_settings_invalidate_full_capture(self):
        sketch = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"
        handler = (sketch / "Rotor-Controller-UDP-Server-RotorHandler.ino").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "rotator_save.inc").write_text(firmware_function(handler, "set_EE_Vars"),
                                                    encoding="utf-8")
            exe = path / ("tracked.exe" if os.name == "nt" else "tracked")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_rotator_tracked_writes.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for snapshot capture tests")
    def test_bounded_snapshot_rejects_concurrent_changes(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / ("capture.exe" if os.name == "nt" else "capture")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_eeprom_capture.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the meter save test")
    def test_meter_save_invalidates_capture_before_writing(self):
        source = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                  "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
        start = source.index("uint8_t EE_Save_State()\n{")
        end = source.index("\n// Mark EEPROM for overwrite", start)
        harness = r"""
#include <cassert>
#include "RFPM_EEPROMCapture.h"
#define RFPM_METER_RECOVERY_INTERLOCK
using Capture = RFPM_EEPROMCapture<904, 16>;
using FullCapture = RFPM_FullEEPROMCapture<4284, 128>;
Capture capture;
FullCapture full_capture;
RFPM_EEPROMWriteRevision writes;
RFPM_EEPROMWriteGate meter_eeprom_gate;
unsigned rejected_writes = 0;
bool meter_recovery_ready = true;
bool meter_output_allowed() { return meter_recovery_ready; }
void meter_eeprom_write_rejected() { ++rejected_writes; meter_recovery_ready = false; }
struct Storage {
    uint8_t bytes[4] = {};
    unsigned writes = 0;
    uint64_t previous_revision = 0;
    bool reject_nested_write = false;
    void update(int address, uint8_t value) {
        assert(capture.state() == Capture::State::Changed);
        assert(full_capture.state() == FullCapture::State::Changed);
        assert(::writes.revision() > previous_revision);
        previous_revision = ::writes.revision();
        if (reject_nested_write) {
            reject_nested_write = false;
            if (!meter_eeprom_gate.write([]() { return true; }))
                meter_eeprom_write_rejected();
        }
        bytes[address] = value;
        ++writes;
    }
} storage;
RFPM_EEPROMWriteObservers<FullCapture, RFPM_EEPROMWriteRevision> full_observers(full_capture, writes);
RFPM_EEPROMWriteObservers<Capture, decltype(full_observers)> observers(capture, full_observers);
RFPM_TrackedEEPROM<Storage, decltype(observers)> meter_eeprom(storage, observers);
struct Debug {
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
} DBG_Serial;
enum { COUPLERSETNUM_OFFSET, OP_MODE_OFFSET, SER_DATA_OUT_OFFSET, ENET_DATA_OUT_OFFSET };
const int NUM_SETS = 21;
int CouplerSetNum = 7, op_mode = 2, ser_data_out = 1, enet_data_out = 0;
int cal_calls = 0;
void Cal_Table() { ++cal_calls; }
int constrain(int value, int low, int high) {
    return value < low ? low : value > high ? high : value;
}
""" + source[start:end] + r"""
int main() {
    assert(capture.begin(904));
    assert(full_capture.begin(4284));
    const uint64_t before_save = writes.revision();
    assert(EE_Save_State() == 1);
    assert(!writes.unchanged(before_save));
    assert(storage.writes == 4 && storage.bytes[0] == 7 && storage.bytes[1] == 2);
    assert(storage.bytes[2] == 1 && storage.bytes[3] == 0 && cal_calls == 1);
    op_mode = 3;
    assert(capture.begin(904));
    assert(full_capture.begin(4284));
    while (full_capture.state() == FullCapture::State::Capturing)
        full_capture.step([](size_t address) { return address == 0 ? 'G' : 0; });
    assert(full_capture.state() == FullCapture::State::Ready);
    const uint64_t before_second_save = writes.revision();
    assert(EE_Save_State() == 1);
    assert(!writes.unchanged(before_second_save));
    assert(storage.writes == 7 && storage.bytes[1] == 2 && cal_calls == 2);
    const uint64_t before_rejected_save = writes.revision();
    CouplerSetNum = 8;
    assert(meter_eeprom_gate.exclusive([&]() {
        assert(EE_Save_State() == 0);
        return true;
    }));
    assert(rejected_writes == 1 && writes.unchanged(before_rejected_save));
    assert(storage.writes == 7 && storage.bytes[0] == 7 && cal_calls == 2);
    meter_recovery_ready = true;
    assert(EE_Save_State() == 1);
    assert(storage.writes == 10 && storage.bytes[0] == 8 && cal_calls == 3);
    storage.reject_nested_write = true;
    assert(EE_Save_State() == 0);
    assert(rejected_writes == 2 && !meter_output_allowed());
}
"""
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            cpp = folder / "test.cpp"
            cpp.write_text(harness, encoding="utf-8")
            exe = folder / ("test.exe" if os.name == "nt" else "test")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(ROOT / "RFPM_Recovery" / "src"), str(cpp), "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the meter table save test")
    def test_meter_table_save_gate_and_failure_propagation(self):
        source = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                  "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
        functions = ["template <typename ConfigWriter>\n" +
                     firmware_function(source, "meter_serialize_configuration")]
        functions += [firmware_function(source, name)
                     for name in ("write_Arduino_EEPROM", "EEPROM_Init_Write")]
        parser = firmware_function(source, "get_remote_cmd")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_table_write.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("table_write.exe" if os.name == "nt" else "table_write")
            for flags in ([], ["-DTEST_DEFAULT_MODE"]):
                subprocess.run(
                    ["g++", "-std=c++11", *flags, "-I", str(path),
                     "-I", str(ROOT / "RFPM_Recovery" / "src"),
                     str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_table_write.cpp"),
                     "-o", str(exe)], check=True,
                )
                subprocess.run([str(exe)], check=True)
        calls = [line.strip() for line in parser.splitlines()
                 if "EEPROM_Init_Write()" in line and not line.strip().startswith("//")]
        self.assertTrue(calls)
        self.assertTrue(all(line.startswith("if (!EEPROM_Init_Write()) return;") for line in calls))
        setup = firmware_function(source, "setup")
        self.assertIn("if (EEPROM_Init_Write() && EE_Save_State())", setup)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for meter setting write tests")
    def test_meter_direct_settings_and_toggles_use_gate(self):
        source = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                  "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
        parser = firmware_function(source, "get_remote_cmd")
        commands = (parser[parser.index("if (cmd1 == 65)"):parser.index("if (cmd1 == 60)")] +
                    parser[parser.index("if (cmd1 == 59)"):parser.index("if (cmd1 == 52)")])
        functions = [firmware_function(source, "meter_update_setting")]
        functions.extend(firmware_function(source, name)
                         for name in ("toggle_enet_data_out", "toggle_ser_data_output"))
        functions.append("void handle_cmd(uint8_t cmd1, float cmd2) {\n" + commands + "\n}")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_setting_writes.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("setting_writes.exe" if os.name == "nt" else "setting_writes")
            subprocess.run(
                ["g++", "-std=c++11", "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_setting_writes.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for meter reset tests")
    def test_meter_reset_gate_and_callers(self):
        source = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                  "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
        parser = firmware_function(source, "get_remote_cmd")
        command = parser[parser.index("if (cmd1 == 194)"):parser.index("if (cmd1 == 195)")]
        functions = [firmware_function(source, name)
                     for name in ("print_Cmd_Progress", "reset_EEPROM", "FactoryRst2_pop_Callback")]
        functions.append("void handle_reset_cmd() {\nuint8_t cmd1 = 194;\n" + command + "\n}")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_reset_write.inc").write_text("\n".join(functions), encoding="utf-8")
            exe = path / ("reset_write.exe" if os.name == "nt" else "reset_write")
            subprocess.run(
                ["g++", "-std=c++11", "-I", str(path), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_reset_write.cpp"),
                 "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for recovery journal tests")
    def test_journal_requires_verified_completion_and_fails_closed(self):
        stub = r"""
#pragma once
#include <stddef.h>
#include <stdint.h>
typedef int32_t lfs_ssize_t;
struct lfs_t { int ready = 0; int pending = 0; int stat_error = 0; int write_error = 0; int attr_error = 0; };
struct lfs_info { int type; };
enum { LFS_ERR_NOENT = -2, LFS_ERR_NOATTR = -61, LFS_ERR_INVAL = -22, LFS_TYPE_DIR = 2 };
int lfs_stat(lfs_t *, const char *, lfs_info *);
int lfs_mkdir(lfs_t *, const char *);
int lfs_rename(lfs_t *, const char *, const char *);
lfs_ssize_t lfs_getattr(lfs_t *, const char *, uint8_t, void *, size_t);
int lfs_setattr(lfs_t *, const char *, uint8_t, const void *, size_t);
int lfs_removeattr(lfs_t *, const char *, uint8_t);
"""
        source = r"""
#include <cassert>
#include <cstring>
#include "RFPM_Recovery.h"
#include "RFPM_EEPROMRestore.h"

lfs_ssize_t lfs_getattr(lfs_t *fs, const char *, uint8_t, void *, size_t) {
    return fs->stat_error || fs->attr_error ? -5 : LFS_ERR_NOATTR;
}
int lfs_setattr(lfs_t *fs, const char *, uint8_t, const void *, size_t) {
    return fs->write_error ? -5 : 0;
}
int lfs_removeattr(lfs_t *fs, const char *, uint8_t) {
    return fs->write_error ? -5 : 0;
}
int lfs_stat(lfs_t *fs, const char *path, lfs_info *info) {
    if (fs->stat_error) return -5;
    int present = !std::strcmp(path, "/meter-v1-ready") ? fs->ready : fs->pending;
    if (!present) return LFS_ERR_NOENT;
    info->type = present == 1 ? LFS_TYPE_DIR : 1;
    return 0;
}
int lfs_mkdir(lfs_t *fs, const char *) {
    if (fs->write_error) return -5;
    fs->pending = 1;
    return 0;
}
int lfs_rename(lfs_t *fs, const char *from, const char *) {
    if (fs->write_error) return -5;
    if (!std::strcmp(from, "/meter-v1-ready")) {
        fs->ready = 0; fs->pending = 1;
    } else {
        fs->pending = 0; fs->ready = 1;
    }
    return 0;
}

int main() {
    using State = RFPM_Recovery::State;
    lfs_t fs;
    RFPM_Recovery journal(fs, RFPM_Recovery::Device::MeterV1);
    assert(journal.state() == State::Unprovisioned);
    assert(!journal.begin_restore());
    assert(journal.begin_provisioning());
    assert(journal.state() == State::Pending);
    assert(!journal.complete_verified([] { return false; }));
    assert(journal.state() == State::Pending);
    bool retry_called = false;
    assert(!journal.complete_verified([&] { retry_called = true; return true; }));
    assert(!retry_called);
    assert(!journal.begin_recovery([] { return false; }));
    assert(journal.begin_recovery([] { return true; }));
    assert(journal.complete_verified([] { return true; }));
    assert(journal.state() == State::Ready);
    assert(journal.begin_restore());
    assert(journal.state() == State::Pending);
    RFPM_Recovery after_restart(fs, RFPM_Recovery::Device::MeterV1);
    assert(after_restart.state() == State::Pending);
    assert(!after_restart.begin_restore());
    assert(after_restart.state() == State::Pending);
    bool verification_called = false;
    assert(!after_restart.complete_verified([&] { verification_called = true; return true; }));
    assert(!verification_called);
    assert(!after_restart.begin_recovery([] { return false; }));
    assert(!after_restart.complete_verified([] { return true; }));
    assert(after_restart.begin_recovery([] { return true; }));
    assert(!after_restart.complete_verified([] { return false; }));
    assert(after_restart.state() == State::Pending);
    assert(!after_restart.complete_verified([] { return true; }));
    assert(after_restart.begin_recovery([] { return true; }));
    bool nested_verification = false;
    assert(after_restart.complete_verified([&] {
        assert(!after_restart.complete_verified([&] { nested_verification = true; return true; }));
        return true;
    }));
    assert(!nested_verification);
    assert(after_restart.state() == State::Ready);

    using Restore = RFPM_EEPROMRestore<2>;
    const uint8_t target[2] = {'G', 7};
    uint8_t contents[2] = {'G', 1};
    auto validate = [](const uint8_t *image, size_t size) {
        return size == 2 && image[0] == 'G';
    };
    auto read = [&](size_t i) { return contents[i]; };
    Restore failed_restore;
    assert(failed_restore.stage(target, 2, 2, validate));
    assert(failed_restore.begin(after_restart, [] { return true; }));
    assert(!after_restart.begin_recovery([] { return true; }));
    failed_restore.step(after_restart, read, [](size_t, uint8_t) { return false; });
    assert(failed_restore.step(after_restart, read, [](size_t, uint8_t) { return false; }) ==
           Restore::State::Failed);
    assert(after_restart.state() == State::Pending);
    assert(!after_restart.complete_verified([] { return true; }));
    assert(after_restart.begin_recovery([] { return true; }));
    assert(after_restart.complete_verified([] { return true; }));

    Restore cancelled;
    assert(cancelled.stage(target, 2, 2, validate));
    assert(cancelled.begin(after_restart, [] { return true; }));
    cancelled.cancel(after_restart);
    assert(cancelled.state() == Restore::State::Failed);
    assert(after_restart.state() == State::Pending);
    assert(!after_restart.complete_verified([] { return true; }));
    assert(after_restart.begin_recovery([] { return true; }));
    assert(after_restart.complete_verified([] { return true; }));

    fs.write_error = 1;
    assert(!after_restart.begin_restore());
    fs.write_error = 0;
    assert(after_restart.state() == State::Error);
    RFPM_Recovery after_failed_transition(fs, RFPM_Recovery::Device::MeterV1);
    assert(after_failed_transition.state() == State::Ready);
    assert(after_failed_transition.ready_binding() == RFPM_Recovery::ReadyBinding::Absent);
    fs.attr_error = 1;
    assert(after_failed_transition.ready_binding() == RFPM_Recovery::ReadyBinding::Error);
    fs.attr_error = 0;
    assert(after_failed_transition.state() == State::Error);

    fs.ready = fs.pending = 1;
    RFPM_Recovery conflicting(fs, RFPM_Recovery::Device::MeterV1);
    assert(conflicting.state() == State::Error);
    fs.pending = 0;
    assert(conflicting.state() == State::Error);
    fs.ready = 2;
    RFPM_Recovery wrong_type(fs, RFPM_Recovery::Device::MeterV1);
    assert(wrong_type.state() == State::Error);
    fs.ready = 0;
    fs.stat_error = 1;
    RFPM_Recovery stat_failure(fs, RFPM_Recovery::Device::MeterV1);
    assert(stat_failure.state() == State::Error);
}
"""
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / "littlefs").mkdir()
            (folder / "littlefs" / "lfs.h").write_text(stub, encoding="utf-8")
            cpp = folder / "test.cpp"
            cpp.write_text(source, encoding="utf-8")
            exe = folder / ("test.exe" if os.name == "nt" else "test")
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                 "-I", str(folder), "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(cpp), "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_journal_with_real_littlefs_and_interrupted_writes(self):
        if not shutil.which("gcc") or not shutil.which("g++"):
            self.skipTest("gcc and g++ are required for LittleFS fault injection")
        roots = []
        if os.environ.get("LOCALAPPDATA"):
            roots.append(Path(os.environ["LOCALAPPDATA"]) / "Arduino15")
        roots.append(Path.home() / ".arduino15")
        sources = []
        for root in roots:
            sources.extend((root / "packages" / "teensy" / "hardware" / "avr").glob(
                "*/libraries/LittleFS/src"))
        if not sources:
            self.skipTest("the Teensy LittleFS source is not installed")
        source = sorted(sources)[-1]
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            source_text = (ROOT / "RF_Wattmeter_Teensy41_PCB_V1" /
                           "RF_Wattmeter_Teensy41_PCB_V1.ino").read_text(encoding="utf-8")
            (folder / "meter_serializer.inc").write_text(
                "template <typename ConfigWriter>\n" +
                firmware_function(source_text, "meter_serialize_configuration"), encoding="utf-8")
            objects = []
            for name in ("lfs", "lfs_util"):
                obj = folder / (name + ".o")
                subprocess.run(
                    ["gcc", "-std=c99", "-O2", "-I", str(source / "littlefs"),
                     "-c", str(source / "littlefs" / (name + ".c")), "-o", str(obj)],
                    check=True,
                )
                objects.append(str(obj))
            exe = folder / ("test.exe" if os.name == "nt" else "test")
            subprocess.run(
                ["g++", "-std=c++11", "-O2", "-I", str(folder), "-I", str(source),
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 "-I", str(ROOT / "RF_Wattmeter_Teensy41_PCB_V1"),
                 "-I", str(ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_recovery_journal.cpp"),
                 *objects, "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)
            maint_exe = folder / ("maint.exe" if os.name == "nt" else "maint")
            subprocess.run(
                ["g++", "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-I", str(source),
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 "-I", str(ROOT / "RF_Wattmeter_Teensy41_PCB_V1"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_maintenance.cpp"),
                 *objects, "-o", str(maint_exe)], check=True,
            )
            subprocess.run([str(maint_exe)], check=True)
            file_cfg_funcs = [
                firmware_function(source_text, "meter_force_outputs_off"),
                firmware_function(source_text, "meter_inhibit_outputs"),
                firmware_function(source_text, "meter_output_allowed"),
                firmware_function(source_text, "meter_enet_enabled"),
                firmware_function(source_text, "meter_refresh_runtime_config"),
                "template <typename Encode>\n" + firmware_function(source_text, "meter_file_save_encoded"),
                firmware_function(source_text, "meter_initialize_file_config"),
                firmware_function(source_text, "meter_update_setting"),
                "template <typename ConfigWriter>\n" + firmware_function(source_text, "meter_serialize_configuration"),
                firmware_function(source_text, "write_Arduino_EEPROM"),
                firmware_function(source_text, "write_Cal_Table_from_Default"),
                firmware_function(source_text, "EE_Save_State"),
                firmware_function(source_text, "reset_EEPROM"),
                firmware_function(source_text, "toggle_enet_data_out"),
                firmware_function(source_text, "toggle_ser_data_output"),
            ]
            (folder / "meter_file_functions.inc").write_text("\n".join(file_cfg_funcs), encoding="utf-8")
            file_cfg_exe = folder / ("meter-file-cfg.exe" if os.name == "nt" else "meter-file-cfg")
            subprocess.run(
                ["g++", "-std=c++11", "-O2",
                 "-I", str(folder), "-I", str(source),
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_meter_file_config.cpp"),
                 *objects, "-o", str(file_cfg_exe)], check=True,
            )
            subprocess.run([str(file_cfg_exe)], check=True)


if __name__ == "__main__":
    unittest.main()
