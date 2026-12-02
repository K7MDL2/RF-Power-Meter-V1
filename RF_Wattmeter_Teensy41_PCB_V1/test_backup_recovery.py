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
            "meter_force_outputs_off", "meter_recovery_image_valid", "meter_initialize_recovery",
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
        self.assertIn("if (meter_output_allowed() && (EEPROM.read(0) != 'G' || RESET_EEPROM == 1))", setup)
        loop = firmware_function(source, "loop")
        for gated_call in ("OTRSP()", "Band_Decoder()", "adRead()", "nexLoop(nex_listen_list)",
                           "meter_snapshot.step("):
            position = loop.index(gated_call)
            self.assertIn("meter_output_allowed()", loop[max(0, position - 180):position])
        parser = firmware_function(source, "get_remote_cmd")
        self.assertLess(parser.index("if (!meter_output_allowed())"), parser.index("meter_eeprom.update("))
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
                     ("rotor_recovery_image_valid", "rotor_motion_allowed")]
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
            direct_methods = set(re.findall(r"\bEEPROM\s*\.\s*(\w+)\s*\(", source))
            self.assertLessEqual(direct_methods, {"read", "get", "length"}, str(path))
            self.assertNotRegex(source, r"\bEEPROM\s*\[")
            self.assertNotRegex(source, r"\beeprom_(?:write|update)\w*\s*\(")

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
using Capture = RFPM_EEPROMCapture<904, 16>;
Capture capture;
struct Storage {
    uint8_t bytes[4] = {};
    unsigned writes = 0;
    void update(int address, uint8_t value) {
        assert(capture.state() == Capture::State::Changed);
        bytes[address] = value;
        ++writes;
    }
} storage;
RFPM_TrackedEEPROM<Storage, Capture> meter_eeprom(storage, capture);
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
    assert(EE_Save_State() == 1);
    assert(storage.writes == 4 && storage.bytes[0] == 7 && storage.bytes[1] == 2);
    assert(storage.bytes[2] == 1 && storage.bytes[3] == 0 && cal_calls == 1);
    op_mode = 3;
    assert(capture.begin(904));
    assert(EE_Save_State() == 1);
    assert(storage.writes == 7 && storage.bytes[1] == 2 && cal_calls == 2);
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

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for recovery journal tests")
    def test_journal_requires_verified_completion_and_fails_closed(self):
        stub = r"""
#pragma once
struct lfs_t { int ready = 0; int pending = 0; int stat_error = 0; int write_error = 0; };
struct lfs_info { int type; };
enum { LFS_ERR_NOENT = -2, LFS_TYPE_DIR = 2 };
int lfs_stat(lfs_t *, const char *, lfs_info *);
int lfs_mkdir(lfs_t *, const char *);
int lfs_rename(lfs_t *, const char *, const char *);
"""
        source = r"""
#include <cassert>
#include <cstring>
#include "RFPM_Recovery.h"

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
    assert(after_restart.complete_verified([] { return true; }));
    assert(after_restart.state() == State::Ready);

    fs.write_error = 1;
    assert(!after_restart.begin_restore());
    fs.write_error = 0;
    assert(after_restart.state() == State::Error);
    RFPM_Recovery after_failed_transition(fs, RFPM_Recovery::Device::MeterV1);
    assert(after_failed_transition.state() == State::Ready);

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
                ["g++", "-std=c++11", "-O2", "-I", str(source),
                 "-I", str(ROOT / "RFPM_Recovery" / "src"),
                 str(ROOT / "RFPM_Recovery" / "tests" / "test_recovery_journal.cpp"),
                 *objects, "-o", str(exe)], check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
