import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_power_sampling import SKETCH, firmware_function


class MeterProtocolFirmwareTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is required for calibration output tests")
    def test_calibration_output_rejects_bad_rows_without_truncating(self):
        source = SKETCH.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_calibration_output.inc").write_text(
                firmware_function(source, "print_cal_table"), encoding="utf-8")
            exe = path / ("cal-output.exe" if os.name == "nt" else "cal-output")
            test = SKETCH.parent.parent / "RFPM_Recovery" / "tests" / "test_meter_calibration_output.cpp"
            subprocess.run(["g++", "-std=c++11", "-static-libstdc++", "-static-libgcc",
                            "-Wall", "-Wextra", "-Werror",
                            "-I", str(path), str(test), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for serial input tests")
    def test_serial_input_is_bounded_and_separate_from_network_buffer(self):
        source = SKETCH.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "meter_serial_input.inc").write_text(
                firmware_function(source, "serial_usb_read"), encoding="utf-8")
            exe = path / ("serial-input.exe" if os.name == "nt" else "serial-input")
            test = SKETCH.parent.parent / "RFPM_Recovery" / "tests" / "test_meter_serial_input.cpp"
            subprocess.run(["g++", "-std=c++11", "-static-libstdc++", "-static-libgcc",
                            "-Wall", "-Wextra", "-Werror",
                            "-I", str(path), str(test), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    @unittest.skipUnless(shutil.which("g++"), "g++ is required for the version response test")
    def test_version_command_emits_protocol_and_firmware_without_writes(self):
        source = SKETCH.read_text(encoding="utf-8")
        parser = firmware_function(source, "get_remote_cmd")
        start = parser.index("if (cmd1 == 51) {")
        end = parser.index("\n                        }", start) + len("\n                        }")
        self.assertLess(parser.index("if (!meter_output_allowed())"), start)
        body = parser[start:end]
        header = SKETCH.with_suffix(".h").read_text(encoding="utf-8")
        self.assertIn('#define METER_PROTOCOL_VERSION 1', header)
        self.assertIn('#define PROG_VERSION "3.2.2"', header)
        harness = r"""
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cstdint>
#define METER_PROTOCOL_VERSION 1
#define PROG_VERSION "3.2.2"
uint8_t METERID = 101, tx_buffer[128];
int sent = 0;
void serial_usb_write() { ++sent; }
int main() {
    uint8_t cmd1 = 51;
""" + body + r"""
    assert(sent == 1);
    assert(std::strcmp((char *)tx_buffer, "101,175,1,3.2.2\r\n") == 0);
    cmd1 = 50;
""" + body + r"""
    assert(sent == 1);
}
"""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            source_file = path / "protocol.cpp"
            source_file.write_text(harness, encoding="utf-8")
            exe = path / ("protocol.exe" if os.name == "nt" else "protocol")
            subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                            str(source_file), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
