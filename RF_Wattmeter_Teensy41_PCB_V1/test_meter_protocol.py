import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_power_sampling import SKETCH, firmware_function


class MeterProtocolFirmwareTests(unittest.TestCase):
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
        self.assertIn('#define PROG_VERSION "3.0.0"', header)
        harness = r"""
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cstdint>
#define METER_PROTOCOL_VERSION 1
#define PROG_VERSION "3.0.0"
uint8_t METERID = 101, tx_buffer[128];
int sent = 0;
void serial_usb_write() { ++sent; }
int main() {
    uint8_t cmd1 = 51;
""" + body + r"""
    assert(sent == 1);
    assert(std::strcmp((char *)tx_buffer, "101,175,1,3.0.0\r\n") == 0);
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
