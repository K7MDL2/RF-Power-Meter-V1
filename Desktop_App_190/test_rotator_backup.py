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
import rotator_backup_gui
import eeprom_backup_gui
import eeprom_restore


ROOT = Path(__file__).resolve().parent.parent
SNAPSHOT_HEADER = ROOT / "Teensy_UDP_Rotator_Controller" / "Rotor-Controller-UDP-Server"


class RotatorBackupTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        patcher = mock.patch.object(eeprom_backup_gui.window_position, "APP_DIR", folder.name)
        patcher.start()
        self.addCleanup(patcher.stop)

    @classmethod
    def setUpClass(cls):
        if not shutil.which("g++"):
            raise unittest.SkipTest("g++ is required for the firmware snapshot test")
        cls.temp = tempfile.TemporaryDirectory()
        folder = Path(cls.temp.name)
        (folder / "EEPROM.h").write_text("""
#pragma once
#include <cstddef>
#include <cstdint>
struct FakeEEPROM {
    uint8_t bytes[18];
    unsigned reads = 0;
    size_t size = 18;
    size_t length() const { return size; }
    uint8_t read(size_t offset) { ++reads; return bytes[offset]; }
};
extern FakeEEPROM EEPROM;
""", encoding="utf-8")
        source = folder / "test.cpp"
        source.write_text(r"""
#include <cassert>
#include <cstring>
#include "RotorSnapshot.h"
FakeEEPROM EEPROM;

int main() {
    const char request[] = "RFPM_SNAPSHOT_V1,0123456789abcdef";
    const uint8_t mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
    char result[160];
    for (unsigned i = 0; i < 18; ++i) EEPROM.bytes[i] = i;
    EEPROM.bytes[0] = 'G';
    assert(RotorSnapshot::crc32("123456789", 9) == 0xcbf43926u);
    assert(RotorSnapshot::response(request, strlen(request), mac, result, sizeof(result)));
    assert(EEPROM.reads == 18);
    puts(result);
    EEPROM.reads = 0;
    assert(!RotorSnapshot::response(request, strlen(request)-1, mac, result, sizeof(result)));
    assert(!RotorSnapshot::response("RFPM_SNAPSHOT_V1,0123456789abcdeF", strlen(request),
                                    mac, result, sizeof(result)));
    assert(EEPROM.reads == 0);
    EEPROM.size = 17;
    assert(!RotorSnapshot::response(request, strlen(request), mac, result, sizeof(result)));
    EEPROM.size = 18;
    EEPROM.bytes[0] = 'R';
    assert(!RotorSnapshot::response(request, strlen(request), mac, result, sizeof(result)));
    EEPROM.bytes[0] = 'G';
    assert(!RotorSnapshot::response(request, strlen(request), mac, result, 10));
}
""", encoding="utf-8")
        cls.exe = folder / ("test.exe" if os.name == "nt" else "test")
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(folder), "-I", str(SNAPSHOT_HEADER),
                        str(source), "-o", str(cls.exe)], check=True)
        cls.packet = subprocess.check_output([str(cls.exe)]).strip()

        enet_source = (SNAPSHOT_HEADER / "Rotor-Controller-UDP-Server-Enet.ino").read_text(
            encoding="utf-8"
        )
        enet_read = enet_source[enet_source.index("uint8_t enet_read(void)"):
                                enet_source.index("uint8_t enet_write(")]
        network_test = folder / "network.cpp"
        network_test.write_text(r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include "RotorSnapshot.h"
FakeEEPROM EEPROM;
struct IPAddress {
    int value;
    bool operator==(IPAddress other) const { return value == other.value; }
};
struct FakeSerial {
    template <typename T> void println(T) {}
} Serial;
struct FakeUDP {
    std::string input, output;
    IPAddress sender{2}, target{0};
    uint16_t sender_port = 2222, target_port = 0;
    int parsePacket() { return static_cast<int>(input.size()); }
    int read(uint8_t *buffer, int count) { memcpy(buffer, input.data(), count); return count; }
    IPAddress remoteIP() { return sender; }
    uint16_t remotePort() { return sender_port; }
    int beginPacket(IPAddress ip, uint16_t port) { target = ip; target_port = port; output.clear(); return 1; }
    size_t write(const uint8_t *data, size_t count) { output.append((const char *)data, count); return count; }
    size_t write(const char *data) { output = data; return output.size(); }
    int endPacket() { return 1; }
} Udp;
#define _NULL 0
uint8_t enet_ready = 1, rx_count = 0, rx_buffer[512], sdata[512];
uint8_t *pSdata1 = sdata, *pSdata2 = sdata;
IPAddress enet_caller_ip{1};
uint16_t enet_caller_port = 1111;
bool enet_caller_known = true;
unsigned long enet_caller_last_seen = 900;
const unsigned long ENET_CALLER_TIMEOUT_MS = 10000;
unsigned long millis() { return 1000; }
uint8_t enet_device_mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
""" + enet_read + r"""
int main() {
    EEPROM.bytes[0] = 'G';
    memcpy(sdata, "100,120,", 8);
    pSdata2 += 8;
    Udp.input = "RFPM_SNAPSHOT_V1,0123456789abcdef";
    assert(enet_read() == 0);
    assert(Udp.output.find("RFPM_SNAPSHOT_V1,0123456789abcdef,rotator-v1,") == 0);
    assert(Udp.target.value == 2 && Udp.target_port == 2222);
    assert(enet_caller_known && enet_caller_ip.value == 1 && enet_caller_port == 1111);
    assert(enet_caller_last_seen == 900 && pSdata1 == sdata && pSdata2 == sdata + 8);
    assert(memcmp(sdata, "100,120,", 8) == 0);
    Udp.input = "RFPM_SNAPSHOT_V1,bad";
    assert(enet_read() == 0 && Udp.output == "RFPM_SNAPSHOT_V1,ERROR");
    assert(enet_caller_known && enet_caller_last_seen == 900);
    Udp.input = "100,120,241,0\n";
    assert(enet_read() == 0 && Udp.output == "RTR1-BUSY");
    enet_caller_known = false;
    Udp.input = "RFPM_SNAPSHOT_V1,0123456789abcdef";
    assert(enet_read() == 0 && !enet_caller_known);
    Udp.input = "RFPM_KEEPALIVE";
    assert(enet_read() == 0 && enet_caller_known);
    assert(enet_caller_ip.value == 2 && enet_caller_port == 2222);
}
""", encoding="utf-8")
        network_exe = folder / ("network.exe" if os.name == "nt" else "network")
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(folder), "-I", str(SNAPSHOT_HEADER),
                        str(network_test), "-o", str(network_exe)], check=True)
        subprocess.run([str(network_exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_firmware_packet_preserves_bytes_and_checks_crc(self):
        snapshot = rotator_backup.parse_response(self.packet, "0123456789abcdef")
        self.assertEqual(snapshot["hardware_id"], "04e9e5010203")
        self.assertEqual(bytes.fromhex(snapshot["eeprom_hex"]), b"G" + bytes(range(1, 18)))
        broken = self.packet.replace(b"470102", b"470103")
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            rotator_backup.parse_response(broken, "0123456789abcdef")
        with self.assertRaisesRegex(ValueError, "Unexpected"):
            rotator_backup.parse_response(self.packet, "fedcba9876543210")

    def test_read_only_udp_backup_and_existing_file_protection(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(3)

        def respond():
            try:
                request, caller = server.recvfrom(128)
                nonce = request.decode("ascii").split(",")[1]
                fields = self.packet.decode("ascii").split(",")
                fields[1] = nonce
                body = ",".join(fields[:-1])
                server.sendto(f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii"), caller)
            finally:
                server.close()

        port = server.getsockname()[1]
        thread = threading.Thread(target=respond)
        thread.start()
        try:
            snapshot = rotator_backup.read_rotator("127.0.0.1", port)
        finally:
            thread.join(timeout=4)
        self.assertFalse(thread.is_alive())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "rotator.json"
            rotator_backup.write_backup(path, snapshot)
            original = path.read_text(encoding="utf-8")
            backup = json.loads(original)
            self.assertEqual(rotator_backup.validate_backup(backup), snapshot)
            with self.assertRaises(FileExistsError):
                rotator_backup.write_backup(path, snapshot)
            self.assertEqual(path.read_text(encoding="utf-8"), original)
            backup["snapshot"]["eeprom_hex"] = "47" + "00" * 17
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                rotator_backup.validate_backup(backup)

    def test_invalid_firmware_response_is_rejected(self):
        for packet in (b"RFPM_SNAPSHOT_V1,ERROR", b"\xff", self.packet[:-1]):
            with self.subTest(packet=packet), self.assertRaises(ValueError):
                rotator_backup.parse_response(packet, "0123456789abcdef")
        with self.assertRaisesRegex(ValueError, "recovery interlock is active"):
            rotator_backup.parse_response(b"RFPM_SNAPSHOT_V1,INTERLOCK", "0123456789abcdef")


class RotatorInspectionTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        patcher = mock.patch.object(eeprom_backup_gui.window_position, "APP_DIR", folder.name)
        patcher.start()
        self.addCleanup(patcher.stop)

    def snapshot(self):
        image = b"G\xff" + struct.pack("<5HBHBh", 245, 775, 359, 1, 1, 4, 4000, 2, -15)
        return {
            "device": "rotator",
            "layout": "rotator-v1",
            "firmware": "3.0.0-recovery-dev1",
            "hardware_id": "04e9e5010203",
            "eeprom_offset": 0,
            "eeprom_hex": image.hex(),
        }

    def test_restore_preflight_saves_matching_rotator_before_image(self):
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            pre_restore_path = Path(folder) / "before.json"
            rotator_backup.write_backup(candidate_path, self.snapshot())
            current = self.snapshot()
            current["eeprom_hex"] = (bytes.fromhex(current["eeprom_hex"])[:1] + b"\x00" +
                                     bytes.fromhex(current["eeprom_hex"])[2:]).hex()
            with mock.patch.object(rotator_backup, "read_rotator", return_value=current) as read:
                candidate, live = eeprom_restore.prepare_restore(
                    "rotator", "192.0.2.2", 7946, candidate_path, pre_restore_path)
            read.assert_called_once_with("192.0.2.2", 7946)
            self.assertEqual(candidate, self.snapshot())
            self.assertEqual(live, current)
            self.assertEqual(rotator_backup.read_backup(pre_restore_path)["snapshot"], current)
            current["hardware_id"] = "04e9e5010204"
            mismatch_path = Path(folder) / "mismatch.json"
            with mock.patch.object(rotator_backup, "read_rotator", return_value=current):
                with self.assertRaisesRegex(ValueError, "hardware ID"):
                    eeprom_restore.prepare_restore("rotator", "192.0.2.2", 7946,
                                                   candidate_path, mismatch_path)
            self.assertFalse(mismatch_path.exists())

    def test_restore_preflight_rejects_equal_adc_endpoints_before_contact(self):
        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            pre_restore_path = Path(folder) / "before.json"
            candidate = self.snapshot()
            image = bytearray.fromhex(candidate["eeprom_hex"])
            image[4:6] = image[2:4]
            candidate["eeprom_hex"] = image.hex()
            rotator_backup.write_backup(candidate_path, candidate)
            with mock.patch.object(rotator_backup, "read_rotator") as read:
                with self.assertRaisesRegex(ValueError, "Equal rotator ADC endpoints"):
                    eeprom_restore.prepare_restore("rotator", "192.0.2.2", 7946,
                                                   candidate_path, pre_restore_path)
            read.assert_not_called()
            self.assertFalse(pre_restore_path.exists())

    def test_compare_decodes_signed_values_and_reports_all_changed_bytes(self):
        first = rotator_backup.make_backup(self.snapshot())
        changed = self.snapshot()
        image = bytearray.fromhex(changed["eeprom_hex"])
        image[1] = 0
        image[16:18] = struct.pack("<h", 7)
        changed["eeprom_hex"] = image.hex()
        changed["hardware_id"] = "04e9e5010204"
        second = rotator_backup.make_backup(changed)
        description = rotator_backup.describe_backups(first, second)
        self.assertIn("Offset: -15", description)
        self.assertIn("Offset: -15 -> 7", description)
        self.assertIn("WARNING: backups are from different devices.", description)
        self.assertIn("0x01: ff -> 00", description)
        self.assertIn("0x10: f1 -> 07", description)
        second["snapshot"]["eeprom_hex"] = first["snapshot"]["eeprom_hex"]
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            rotator_backup.describe_backups(first, second)

    def test_read_backup_rejects_oversized_and_tampered_files(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "backup.json"
            rotator_backup.write_backup(path, self.snapshot())
            self.assertEqual(rotator_backup.read_backup(path)["snapshot"], self.snapshot())
            path.write_text("x" * (rotator_backup.MAX_BACKUP_CHARS + 1), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "too large"):
                rotator_backup.read_backup(path)
            path.write_text("[" * 1500 + "]" * 1500, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "nested too deeply|Invalid backup fields"):
                rotator_backup.read_backup(path)

    def test_gui_saves_backup_and_reports_existing_file(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "backup.json")
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value=path),
                  mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(eeprom_backup_gui.tk, "Label"),
                  mock.patch.object(eeprom_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup_gui.rotator_backup, "read_rotator", return_value=self.snapshot()) as read,
                  mock.patch.object(eeprom_backup_gui.messagebox, "showinfo") as info,
                  mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error):
                rotator_backup_gui.backup_rotator(None, "192.168.2.189", 7946)
                self.assertEqual(rotator_backup.read_backup(path)["snapshot"], self.snapshot())
                read.assert_called_with("192.168.2.189", 7946)
                info.assert_called_once()
                before = Path(path).read_bytes()
                rotator_backup_gui.backup_rotator(None, "192.168.2.189", 7946)
                error.assert_called_once()
                self.assertEqual(Path(path).read_bytes(), before)

    def test_gui_reports_unexpected_worker_exit(self):
        thread = mock.Mock()
        thread.is_alive.return_value = False
        progress = mock.Mock()
        progress.after.side_effect = lambda delay, callback: callback()
        with (mock.patch.object(eeprom_backup_gui.filedialog, "asksaveasfilename", return_value="unused.json"),
              mock.patch.object(eeprom_backup_gui.tk, "Toplevel", return_value=progress),
              mock.patch.object(eeprom_backup_gui.tk, "Label"),
              mock.patch.object(eeprom_backup_gui.threading, "Thread", return_value=thread),
              mock.patch.object(eeprom_backup_gui.messagebox, "showerror") as error):
            rotator_backup_gui.backup_rotator(None, "192.168.2.189", 7946)
            self.assertIn("unexpectedly", error.call_args.args[1])
            progress.destroy.assert_called_once()


if __name__ == "__main__":
    unittest.main()
