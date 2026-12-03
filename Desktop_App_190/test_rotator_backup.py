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
import rotator_config_recovery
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
    uint8_t file_image[18];
    memcpy(file_image, EEPROM.bytes, sizeof file_image);
    file_image[1] = 0xfe;
    EEPROM.reads = 0;
    assert(RotorSnapshot::response_image(request, strlen(request), mac, file_image,
                                         sizeof file_image, result, sizeof result));
    assert(strstr(result, ",47fe0203") && EEPROM.reads == 0);
    assert(!RotorSnapshot::response_image(request, strlen(request), mac, file_image,
                                          sizeof file_image - 1, result, sizeof result));
    assert(!RotorSnapshot::response_image(request, strlen(request), mac, nullptr,
                                          sizeof file_image, result, sizeof result));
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
        enet_helpers = enet_source[enet_source.index("#if defined(RFPM_ROTATOR_UDP_MIGRATION)"):
                                   enet_source.index("#ifdef RFPM_ROTATOR_UDP_MIGRATION\n#include")]
        network_test = folder / "network.cpp"
        network_test.write_text(r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include "RotorSnapshot.h"
#ifdef RFPM_ROTATOR_FILE_CONFIG
#include "RFPM_RecoveryStatus.h"
uint8_t rotor_config_image[18] = {'G', 0x42};
bool ready = true;
bool rotor_motion_allowed() { return ready; }
RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
#endif
FakeEEPROM EEPROM;
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
#include "RotorMigration.h"
bool &rotor_config_ready = ready;
#ifdef RFPM_ROTATOR_UDP_RESTORE
#include "RotorFileRestore.h"
#include "RotorConfigRecovery.h"
#include "RotorHistory.h"
#include "RFPM_CRC32.h"
struct lfs_t {};
uint8_t disk_image[18] = {}, staged_image[18] = {};
uint8_t history_image[18] = {'G', 0x33};
unsigned history_reads = 0;
bool history_missing = false;
bool disk_failure = false;
struct FakeStorage { lfs_t fs; lfs_t *filesystem() { return &fs; } } rotor_config_storage;
struct RotorConfigStore {
    enum class Status { Ready, StorageError };
    RotorConfigStore(lfs_t &, int device) { assert(device == 2); }
    template <typename Validate> Status load_active(uint8_t *image, Validate) {
        assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
        if (disk_failure) return Status::StorageError;
        memcpy(image, disk_image, sizeof disk_image);
        return Status::Ready;
    }
    template <typename Validate> Status load_version(size_t version, uint8_t *image, Validate) {
        ++history_reads;
        if (version < 1 || version > 5 || history_missing || disk_failure) return Status::StorageError;
        memcpy(image, history_image, sizeof history_image);
        return Status::Ready;
    }
    template <typename Validate> bool stage(const uint8_t *image, uint32_t crc, Validate) {
        assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
        if (disk_failure || crc != RFPM_CRC32::compute(image, sizeof staged_image)) return false;
        memcpy(staged_image, image, sizeof staged_image);
        return true;
    }
    template <typename Validate> bool commit(Validate) {
        assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
        if (disk_failure) return false;
        memcpy(disk_image, staged_image, sizeof disk_image);
        return true;
    }
    template <typename Validate> bool resolve_interrupted(bool keep_new, Validate) {
        assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
        if (disk_failure) return false;
        if (!keep_new) memcpy(disk_image, history_image, sizeof disk_image);
        return true;
    }
    template <typename Validate> bool recover_invalid_active(size_t version, Validate) {
        assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
        if (disk_failure || version < 1 || version > 5) return false;
        memcpy(disk_image, history_image, sizeof disk_image);
        return true;
    }
};
#else
struct FakeStorage {} rotor_config_storage;
#endif
uint8_t MoveRotor = 0, MovetoPreset = 0;
uint16_t RotorTargetAZ = 0;
const int STOP = 0, OFF = 0;
unsigned stopped = 0, rebooted = 0, imports = 0;
void allOff() { assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Pending); ++stopped; }
void reboot() { ++rebooted; }
bool rotor_config_valid(const uint8_t *, size_t) { return true; }
#ifdef RFPM_ROTATOR_UDP_MIGRATION
namespace RFPM_ConfigMigration {
enum class Result { ImportedNeedsReboot, AlreadyConfigured, ConfirmationRequired, UnsupportedLegacy,
                    InvalidLegacy, BackupFailed, RecoveryRequired, StorageUnavailable, WriteOutcomeUnknown };
template <size_t Size, typename Storage, typename Legacy, typename Validate, typename Backup>
Result import_legacy(Storage &, Legacy &legacy, uint8_t device, bool confirmed, Validate, Backup backup) {
    assert(Size == 18 && device == 2 && confirmed);
    ++imports;
    return backup(legacy.bytes, Size) ? Result::ImportedNeedsReboot : Result::BackupFailed;
}
}
#endif
#endif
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
    bool fail_begin = false, fail_end = false;
    int parsePacket() { return static_cast<int>(input.size()); }
    int read(uint8_t *buffer, int count) { memcpy(buffer, input.data(), count); return count; }
    IPAddress remoteIP() { return sender; }
    uint16_t remotePort() { return sender_port; }
    int beginPacket(IPAddress ip, uint16_t port) {
        target = ip; target_port = port; output.clear(); return !fail_begin;
    }
    size_t write(const uint8_t *data, size_t count) { output.append((const char *)data, count); return count; }
    size_t write(const char *data) { output = data; return output.size(); }
    int endPacket() { return !fail_end; }
} Udp;
#define _NULL 0
uint8_t enet_ready = 1, rx_count = 0, rx_buffer[512], sdata[512];
uint8_t *pSdata1 = sdata, *pSdata2 = sdata;
IPAddress enet_caller_ip{1};
uint16_t enet_caller_port = 1111;
bool enet_caller_known = true;
unsigned long enet_caller_last_seen = 900;
const unsigned long ENET_CALLER_TIMEOUT_MS = 10000;
unsigned long clock_ms = 1000;
unsigned long millis() { return clock_ms; }
uint8_t enet_device_mac[] = {4, 0xe9, 0xe5, 1, 2, 3};
""" + enet_helpers + enet_read + r"""
int main() {
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
    RotorMaintenanceReboot timer;
    const char request[] = "RFPM_FILE_RESTORE_V1,0123456789abcdef,rest";
    const char ack[] = "RFPM_MAINT_ACK_V1,0123456789abcdef";
    assert(timer.begin(request, strlen(request), 0xfffffff0u));
    assert(!timer.due(0x00001377u));
    assert(!timer.acknowledge(ack, strlen(ack), 0x00001378u));
    assert(timer.due(0x00001378u));
    assert(timer.begin(request, strlen(request), 1000));
    assert(timer.acknowledge(ack, strlen(ack), 1100));
    assert(timer.acknowledge(ack, strlen(ack), 1200));
    assert(!timer.due(1349) && timer.due(1350));
#endif
    EEPROM.bytes[0] = 'G';
    memcpy(sdata, "100,120,", 8);
    pSdata2 += 8;
    Udp.input = "RFPM_SNAPSHOT_V1,0123456789abcdef";
    assert(enet_read() == 0);
    assert(Udp.output.find("RFPM_SNAPSHOT_V1,0123456789abcdef,rotator-v1,") == 0);
#ifdef RFPM_ROTATOR_FILE_CONFIG
    assert(Udp.output.find(",4742") != std::string::npos && EEPROM.reads == 0);
    ready = false;
    assert(enet_read() == 0 && Udp.output == "RFPM_SNAPSHOT_V1,INTERLOCK");
    Udp.input = "RFPM_LEGACY_V1,0123456789abcdef";
    for (auto state : {RFPM_RecoveryStatus::State::Blank, RFPM_RecoveryStatus::State::Unprovisioned}) {
        rotor_recovery_status = state;
        EEPROM.reads = 0;
        assert(enet_read() == 0);
        assert(Udp.output.find("RFPM_LEGACY_V1,0123456789abcdef,rotator-v1,") == 0);
        assert(EEPROM.reads == 18);
        if (state == RFPM_RecoveryStatus::State::Blank) puts(Udp.output.c_str());
        assert(Udp.target.value == 2 && Udp.target_port == 2222);
        assert(enet_caller_known && enet_caller_ip.value == 1 && enet_caller_port == 1111);
    }
    for (auto state : {RFPM_RecoveryStatus::State::Ready, RFPM_RecoveryStatus::State::Pending,
                       RFPM_RecoveryStatus::State::RecoveryRequired, RFPM_RecoveryStatus::State::InvalidImage,
                       RFPM_RecoveryStatus::State::Unavailable, RFPM_RecoveryStatus::State::Error}) {
        rotor_recovery_status = state;
        EEPROM.reads = 0;
        assert(enet_read() == 0 && Udp.output == "RFPM_LEGACY_V1,INTERLOCK");
        assert(EEPROM.reads == 0);
    }
    rotor_recovery_status = RFPM_RecoveryStatus::State::Blank;
    Udp.input = "RFPM_LEGACY_V1,broken";
    assert(enet_read() == 0 && Udp.output == "RFPM_LEGACY_V1,ERROR");
#ifdef RFPM_ROTATOR_UDP_MIGRATION
    Udp.input = "RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010203,47" + std::string(34, '0');
    EEPROM.bytes[1] = 1;
    assert(enet_read() == 0 && Udp.output.find(",MISMATCH,") != std::string::npos);
    assert(stopped == 1 && imports == 1 && rebooted == 0);
    assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Blank && !ready);
    EEPROM.bytes[1] = 0;
    assert(enet_read() == 0 && Udp.output.find(",IMPORTED_ACK,") != std::string::npos);
    assert(stopped == 2 && imports == 2 && rebooted == 0);
    assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Pending && !ready);
    assert(Udp.target.value == 2 && Udp.target_port == 2222);
    assert(enet_caller_known && enet_caller_ip.value == 1 && enet_caller_port == 1111);
    assert(enet_read() == 0 && imports == 2);
    Udp.input = "RFPM_MAINT_ACK_V1,0123456789abcdef";
    Udp.sender.value = 3;
    assert(enet_read() == 0 && !maintenance_reboot.due(clock_ms));
    Udp.sender.value = 2;
    Udp.sender_port = 2223;
    assert(enet_read() == 0 && !maintenance_reboot.due(clock_ms));
    Udp.sender_port = 2222;
    Udp.input = "RFPM_MAINT_ACK_V1,ffffffffffffffff";
    assert(enet_read() == 0 && !maintenance_reboot.due(clock_ms));
    Udp.input = "RFPM_MAINT_ACK_V1,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output == Udp.input + ",ACCEPTED");
    clock_ms += 249;
    enet_service_maintenance_reboot();
    assert(rebooted == 0);
    ++clock_ms;
    enet_service_maintenance_reboot();
    assert(rebooted == 1);
    maintenance_reboot = RotorMaintenanceReboot();
    for (int failure = 0; failure < 2; ++failure) {
        rotor_recovery_status = RFPM_RecoveryStatus::State::Blank;
        Udp.fail_begin = failure == 0;
        Udp.fail_end = failure == 1;
        Udp.input = "RFPM_MIGRATE_V1,0123456789abcdef,04e9e5010203,47" + std::string(34, '0');
        const unsigned prior_reboots = rebooted;
        assert(enet_read() == 0 && rebooted == prior_reboots);
        assert(rotor_recovery_status == RFPM_RecoveryStatus::State::Pending && !ready);
        clock_ms += 5000;
        Udp.input = "RFPM_MAINT_ACK_V1,0123456789abcdef";
        assert(enet_read() == 0);
        enet_service_maintenance_reboot();
        assert(rebooted == prior_reboots + 1);
        maintenance_reboot = RotorMaintenanceReboot();
    }
    Udp.fail_begin = Udp.fail_end = false;
#endif
#ifdef RFPM_ROTATOR_UDP_RESTORE
    ready = true;
    rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
    memcpy(disk_image, rotor_config_image, sizeof disk_image);
    const std::string first = "4742" + std::string(32, '0');
    const std::string second = "4743" + std::string(32, '0');
    const std::string base = "RFPM_FILE_RESTORE_V1,0123456789abcdef,04e9e5010203,";
    unsigned prior_stops = stopped, prior_reboots = rebooted;
    Udp.input = "RFPM_HISTORY_V1,1,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output.find("RFPM_HISTORY_V1,1,0123456789abcdef,rotator-v1,") == 0);
    assert(history_reads == 1 && stopped == prior_stops && ready);
    assert(Udp.target.value == 2 && Udp.target_port == 2222);
    assert(enet_caller_known && enet_caller_ip.value == 1 && enet_caller_port == 1111);
    puts(Udp.output.c_str());
    for (unsigned version = 2; version <= 5; ++version) {
        Udp.input = "RFPM_HISTORY_V1," + std::to_string(version) + ",0123456789abcdef";
        assert(enet_read() == 0 && Udp.output.find("RFPM_HISTORY_V1," + std::to_string(version) + ",") == 0);
    }
    assert(history_reads == 5 && stopped == prior_stops && ready);
    history_missing = true;
    Udp.input = "RFPM_HISTORY_V1,2,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output == "RFPM_HISTORY_V1,UNAVAILABLE" && history_reads == 6);
    history_missing = false;
    Udp.input = "RFPM_HISTORY_V1,0,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output == "RFPM_HISTORY_V1,ERROR" && history_reads == 6);
    Udp.input = "RFPM_HISTORY_V1,1,bad";
    assert(enet_read() == 0 && Udp.output == "RFPM_HISTORY_V1,ERROR" && history_reads == 6);
    ready = false;
    Udp.input = "RFPM_HISTORY_V1,1,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output == "RFPM_HISTORY_V1,INTERLOCK" && history_reads == 6);
    ready = true;
    Udp.input = "RFPM_FILE_RESTORE_V1,0123456789abcdef,CAP";
    assert(enet_read() == 0 && Udp.output.find(",CAPABLE,") != std::string::npos);
    assert(stopped == prior_stops && rebooted == prior_reboots && ready);
    Udp.input = base + second + "," + first;
    assert(enet_read() == 0 && Udp.output.find(",MISMATCH,") != std::string::npos);
    assert(stopped == prior_stops && rebooted == prior_reboots && ready);
    Udp.input = base + first + "," + second;
    Udp.fail_end = true;
    MoveRotor = MovetoPreset = 1;
    RotorTargetAZ = 100;
    assert(enet_read() == 0 && rebooted == prior_reboots);
    assert(stopped == prior_stops + 1 && !ready && MoveRotor == STOP && MovetoPreset == OFF);
    assert(RotorTargetAZ == 0 && rotor_recovery_status == RFPM_RecoveryStatus::State::Pending);
    assert(disk_image[1] == 0x43 && rotor_config_image[1] == 0x42);
    Udp.fail_end = false;
    Udp.input = "RFPM_RECOVERY_V1,0123456789abcdef";
    assert(enet_read() == 0 && Udp.output.find(",PENDING,") != std::string::npos);
    Udp.input = base + first + "," + second;
    assert(enet_read() == 0 && stopped == prior_stops + 1);
    clock_ms += 5000;
    enet_service_maintenance_reboot();
    assert(rebooted == prior_reboots + 1);
    maintenance_reboot = RotorMaintenanceReboot();
    memcpy(rotor_config_image, disk_image, sizeof disk_image);
    ready = true;
    rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
    assert(enet_read() == 0 && Udp.output.find(",MISMATCH,") != std::string::npos);
    assert(stopped == prior_stops + 1 && rebooted == prior_reboots + 1 && ready);
    rotor_config_image[1] = disk_image[1] = 0x42;
    Udp.input = base + first + "," + first;
    assert(enet_read() == 0 && Udp.output.find(",UNCHANGED,") != std::string::npos);
    assert(ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Ready);
    assert(stopped == prior_stops + 2 && rebooted == prior_reboots + 1);
    disk_failure = true;
    assert(enet_read() == 0 && Udp.output.find(",UNKNOWN,") != std::string::npos);
    assert(!ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Error);
    assert(rebooted == prior_reboots + 1);
    disk_failure = false;
#endif
    Udp.input = "RFPM_SNAPSHOT_V1,0123456789abcdef";
    rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
    ready = true;
#endif
    assert(Udp.target.value == 2 && Udp.target_port == 2222);
    assert(enet_caller_known && enet_caller_ip.value == 1 && enet_caller_port == 1111);
    assert(enet_caller_last_seen == 900 && pSdata1 == sdata && pSdata2 == sdata + 8);
    assert(memcmp(sdata, "100,120,", 8) == 0);
    Udp.input = "RFPM_SNAPSHOT_V1,bad";
    assert(enet_read() == 0 && Udp.output == "RFPM_SNAPSHOT_V1,ERROR");
    assert(enet_caller_known && enet_caller_last_seen == 900);
    clock_ms = 1000;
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
        for file_config, migration, restore in ((False, False, False), (True, False, False),
                                                (True, True, False), (True, False, True),
                                                (True, True, True)):
            subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                            *(["-DRFPM_ROTATOR_FILE_CONFIG"] if file_config else []),
                            *(["-DRFPM_ROTATOR_UDP_MIGRATION"] if migration else []),
                            *(["-DRFPM_ROTATOR_UDP_RESTORE"] if restore else []),
                            "-I", str(folder), "-I", str(SNAPSHOT_HEADER),
                            "-I", str(ROOT / "RFPM_Recovery" / "src"),
                            str(network_test), "-o", str(network_exe)], check=True)
            output = subprocess.check_output([str(network_exe)]).strip()
            if file_config:
                cls.legacy_packet = output.splitlines()[0]
            if restore:
                cls.history_packet = output.splitlines()[1]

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

    def test_legacy_capture_checks_state_and_device(self):
        state = {"layout": "rotator-v1", "hardware_id": "04e9e5010203", "state": "BLANK"}
        snapshot = rotator_backup.parse_response(self.packet, "0123456789abcdef")
        with mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, state]), \
             mock.patch.object(rotator_backup, "_read_snapshot", return_value=snapshot) as read:
            self.assertEqual(rotator_backup.read_legacy_rotator("host"), snapshot)
            read.assert_called_once_with("host", 7946, rotator_backup.LEGACY_PROTOCOL)
        for bad in (dict(state, state="READY"), dict(state, state="RECOVERY_REQUIRED")):
            with self.subTest(state=bad), \
                 mock.patch.object(rotator_backup.recovery_status, "read_status", return_value=bad), \
                 mock.patch.object(rotator_backup, "_read_snapshot") as read:
                with self.assertRaisesRegex(ValueError, "requires blank"):
                    rotator_backup.read_legacy_rotator("host")
                read.assert_not_called()
        for after in (dict(state, state="UNPROVISIONED"), dict(state, hardware_id="000000000000")):
            with self.subTest(after=after), \
                 mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, after]), \
                 mock.patch.object(rotator_backup, "_read_snapshot", return_value=snapshot):
                with self.assertRaisesRegex(ValueError, "changed"):
                    rotator_backup.read_legacy_rotator("host")
        with mock.patch.object(rotator_backup.recovery_status, "read_status", side_effect=[state, state]), \
             mock.patch.object(rotator_backup, "_read_snapshot", return_value=dict(snapshot, hardware_id="000000000000")):
            with self.assertRaisesRegex(ValueError, "changed"):
                rotator_backup.read_legacy_rotator("host")

    def test_legacy_protocol_response_is_distinct(self):
        snapshot = rotator_backup.parse_response(self.legacy_packet, "0123456789abcdef", rotator_backup.LEGACY_PROTOCOL)
        self.assertEqual(snapshot["hardware_id"], "04e9e5010203")
        with self.assertRaisesRegex(ValueError, "Unexpected"):
            rotator_backup.parse_response(self.legacy_packet, "0123456789abcdef")

    def test_history_response_binds_version_and_checksum(self):
        snapshot = rotator_backup.parse_response(
            self.history_packet, "0123456789abcdef", rotator_backup.HISTORY_PROTOCOL, 1)
        self.assertEqual(snapshot["hardware_id"], "04e9e5010203")
        self.assertTrue(snapshot["eeprom_hex"].startswith("4733"))
        with self.assertRaisesRegex(ValueError, "version"):
            rotator_backup.parse_response(self.history_packet, "0123456789abcdef",
                                          rotator_backup.HISTORY_PROTOCOL, 2)
        with self.assertRaisesRegex(ValueError, "checksum"):
            rotator_backup.parse_response(self.history_packet.replace(b"4733", b"4734"),
                                          "0123456789abcdef", rotator_backup.HISTORY_PROTOCOL, 1)
        with self.assertRaisesRegex(ValueError, "Unexpected"):
            rotator_backup.parse_response(self.history_packet, "fedcba9876543210",
                                          rotator_backup.HISTORY_PROTOCOL, 1)
        for status in ("UNAVAILABLE", "INTERLOCK", "ERROR"):
            with self.subTest(status=status), self.assertRaises(ValueError):
                rotator_backup.parse_response(f"RFPM_HISTORY_V1,{status}".encode(),
                                              "0123456789abcdef", rotator_backup.HISTORY_PROTOCOL, 1)

    def test_legacy_capture_udp_and_verified_file(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(3)

        def respond():
            try:
                for protocol in ("RFPM_RECOVERY_V1", "RFPM_LEGACY_V1", "RFPM_RECOVERY_V1"):
                    request, caller = server.recvfrom(128)
                    fields = request.decode("ascii").strip().split(",")
                    if fields[0] != protocol:
                        return
                    if protocol == "RFPM_LEGACY_V1":
                        parts = self.legacy_packet.decode("ascii").split(",")
                        parts[1] = fields[1]
                        body = ",".join(parts[:-1])
                    else:
                        body = f"{protocol},{fields[1]},rotator-v1,04e9e5010203,BLANK"
                    server.sendto(f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii"), caller)
            finally:
                server.close()

        port = server.getsockname()[1]
        thread = threading.Thread(target=respond)
        thread.start()
        try:
            snapshot = rotator_backup.read_legacy_rotator("127.0.0.1", port)
        finally:
            thread.join(timeout=4)
        self.assertFalse(thread.is_alive())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "legacy.json"
            rotator_backup.write_backup(path, snapshot)
            self.assertEqual(rotator_backup.read_backup(path)["snapshot"], snapshot)
            with self.assertRaises(FileExistsError):
                rotator_backup.write_backup(path, snapshot)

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

    def test_manual_recovery_response_checksum_and_identity(self):
        nonce = "0123456789abcdef"
        hardware = "04e9e5010203"
        body = f"{rotator_config_recovery.PROTOCOL},{nonce},{hardware},RESOLVED"
        packet = f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")
        self.assertEqual(rotator_config_recovery.parse_response(packet, nonce, hardware), "RESOLVED")
        with self.assertRaisesRegex(ValueError, "different device"):
            rotator_config_recovery.parse_response(packet, nonce, "04e9e5010204")
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            rotator_config_recovery.parse_response(packet[:-1] + b"0", nonce, hardware)
        with self.assertRaisesRegex(ValueError, "Unexpected"):
            rotator_config_recovery.parse_response(b"RFPM_CONFIG_RECOVERY_V1,ERROR",
                                                   nonce, hardware)

    def test_manual_recovery_transport_sends_probe_then_one_write(self):
        snapshot = {
            "device": "rotator", "layout": "rotator-v1",
            "firmware": "3.1.0-recovery-dev1", "hardware_id": "04e9e5010203",
            "eeprom_offset": 0, "eeprom_hex": "47" + "00" * 17,
        }
        status = {"layout": "rotator-v1", "hardware_id": snapshot["hardware_id"],
                  "state": "RECOVERY_REQUIRED"}
        ready_status = dict(status, state="READY")
        class RecoverySocket:
            def __init__(self, result):
                self.requests = []
                self.result = result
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
                    return self.requests[-1] + b",ACCEPTED"
                if fields[-1] == "CAP":
                    result = "CAPABLE"
                else:
                    result = self.result
                body = f"{rotator_config_recovery.PROTOCOL},{fields[1]},{snapshot['hardware_id']},{result}"
                return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")
        for result in ("RESOLVED", "RESOLVED_ACK"):
            sock = RecoverySocket(result)
            with (mock.patch.object(rotator_config_recovery.recovery_status, "read_status",
                                    side_effect=[status, ready_status]),
                  mock.patch.object(rotator_config_recovery.rotator_backup, "read_rotator",
                                    return_value=snapshot),
                  mock.patch.object(rotator_config_recovery.socket, "socket",
                                    return_value=sock)):
                actual = rotator_config_recovery.recover(
                    "192.0.2.2", 7946, "KEEP_NEW", confirmed=True)
            self.assertEqual(actual, snapshot)
            self.assertEqual(len(sock.requests), 3 if result.endswith("_ACK") else 2)
            self.assertIn(b",CAP", sock.requests[0])
            self.assertTrue(sock.requests[1].endswith(b",KEEP_NEW"))
            if result.endswith("_ACK"):
                nonce = sock.requests[1].decode("ascii").split(",")[1]
                self.assertEqual(sock.requests[2], f"RFPM_MAINT_ACK_V1,{nonce}".encode("ascii"))

    def test_manual_recovery_requires_confirmation_and_valid_operation(self):
        with self.assertRaisesRegex(ValueError, "confirmation"):
            rotator_config_recovery.recover("192.0.2.2", 7946, "KEEP_NEW", confirmed=False)
        with self.assertRaisesRegex(ValueError, "Invalid recovery operation"):
            rotator_config_recovery.recover("192.0.2.2", 7946, "BAD", confirmed=True)

    def test_manual_recovery_missing_reply_or_ack_is_read_only_verified(self):
        hardware = "04e9e5010203"
        nonce = "0123456789abcdef"
        status = {"layout": "rotator-v1", "hardware_id": hardware, "state": "RECOVERY_REQUIRED"}

        def packet(result):
            body = f"{rotator_config_recovery.PROTOCOL},{nonce},{hardware},{result}"
            return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")

        for missing_ack in (False, True):
            for available in (False, True):
                sock = mock.MagicMock()
                sock.__enter__.return_value = sock
                sock.send.side_effect = lambda data: len(data)
                responses = [packet("CAPABLE")]
                if missing_ack:
                    responses.append(packet("RESOLVED_ACK"))
                responses.append(TimeoutError("lost packet"))
                sock.recv.side_effect = responses
                outcome = ({"hardware_id": hardware, "eeprom_hex": "47" + "00" * 17} if available
                           else rotator_config_recovery.RecoveryOutcomeUnknown("unavailable"))
                with self.subTest(missing_ack=missing_ack, available=available), \
                     mock.patch.object(rotator_config_recovery.recovery_status, "read_status", return_value=status), \
                     mock.patch.object(rotator_config_recovery.secrets, "token_hex", return_value=nonce), \
                     mock.patch.object(rotator_config_recovery.socket, "socket", return_value=sock), \
                     mock.patch.object(rotator_config_recovery, "_verify_recovery",
                                       side_effect=outcome if not available else None,
                                       return_value=outcome) as verify:
                    with self.assertRaises(rotator_config_recovery.RecoveryOutcomeUnknown) as error:
                        rotator_config_recovery.recover("host", 7946, "KEEP_NEW", confirmed=True)
                    self.assertIn("acknowledgement was not confirmed" if missing_ack else "reply not received",
                                  str(error.exception))
                    self.assertIn("active image" if available else "could not confirm READY", str(error.exception))
                    self.assertEqual(sock.send.call_count, 3 if missing_ack else 2)
                    verify.assert_called_once_with("host", 7946, hardware, timeout=30)

    def test_manual_recovery_preflight_failure_sends_no_write(self):
        with (mock.patch.object(rotator_config_recovery.recovery_status, "read_status",
                                side_effect=ValueError("Invalid recovery status response")),
              mock.patch.object(rotator_config_recovery.socket, "socket") as socket_factory):
            with self.assertRaisesRegex(ValueError, "preflight.*no recovery write was sent"):
                rotator_config_recovery.recover("192.0.2.2", 7946, "KEEP_NEW", confirmed=True)
            socket_factory.assert_not_called()

    def test_manual_recovery_verification_failure_is_unknown_after_write(self):
        hardware = "04e9e5010203"
        status = {"layout": "rotator-v1", "hardware_id": hardware, "state": "RECOVERY_REQUIRED"}
        class RecoverySocket:
            def __init__(self):
                self.requests = []
            def __enter__(self):
                return self
            def __exit__(self, *_):
                pass
            def connect(self, address):
                pass
            def settimeout(self, timeout):
                pass
            def send(self, request):
                self.requests.append(request)
                return len(request)
            def recv(self, _):
                fields = self.requests[-1].decode("ascii").split(",")
                result = "CAPABLE" if fields[-1] == "CAP" else "RESOLVED"
                body = f"{rotator_config_recovery.PROTOCOL},{fields[1]},{hardware},{result}"
                return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")
        for failure in ("invalid status", "wrong snapshot identity"):
            with self.subTest(failure=failure):
                sock = RecoverySocket()
                ready = dict(status, state="READY")
                statuses = [status, ValueError("Invalid recovery status response")] if failure == "invalid status" else [status, ready]
                with (mock.patch.object(rotator_config_recovery.recovery_status, "read_status",
                                        side_effect=statuses),
                      mock.patch.object(rotator_config_recovery.rotator_backup, "read_rotator",
                                        return_value={"hardware_id": "000000000000"}),
                      mock.patch.object(rotator_config_recovery.socket, "socket", return_value=sock)):
                    with self.assertRaisesRegex(rotator_config_recovery.RecoveryOutcomeUnknown,
                                                "write was sent; verification failed"):
                        rotator_config_recovery.recover("192.0.2.2", 7946, "KEEP_NEW", confirmed=True)
                self.assertEqual(len(sock.requests), 2)
                self.assertTrue(sock.requests[-1].endswith(b",KEEP_NEW"))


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

    def test_file_migration_preflight_requires_exact_legacy_match(self):
        with tempfile.TemporaryDirectory() as folder:
            original_path = Path(folder) / "original.json"
            current_path = Path(folder) / "current.json"
            original = self.snapshot()
            rotator_backup.write_backup(original_path, original)
            current = dict(original, firmware="3.1.0-recovery-dev1")
            with mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=current) as read:
                before, live = eeprom_restore.prepare_rotator_file_migration(
                    "192.0.2.2", 7946, original_path, current_path)
            read.assert_called_once_with("192.0.2.2", 7946)
            self.assertEqual((before, live), (original, current))
            self.assertEqual(rotator_backup.read_backup(current_path)["snapshot"], current)
            saved = current_path.read_bytes()
            with mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=current):
                with self.assertRaises(FileExistsError):
                    eeprom_restore.prepare_rotator_file_migration(
                        "192.0.2.2", 7946, original_path, current_path)
            self.assertEqual(current_path.read_bytes(), saved)
            changed = bytearray.fromhex(current["eeprom_hex"])
            changed[1] ^= 1
            mismatches = (dict(current, hardware_id="04e9e5010204"),
                          dict(current, eeprom_hex=changed.hex()))
            for mismatch in mismatches:
                with self.subTest(mismatch=mismatch):
                    output = Path(folder) / "mismatch.json"
                    with mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=mismatch):
                        with self.assertRaisesRegex(ValueError, "do(?:es)? not match"):
                            eeprom_restore.prepare_rotator_file_migration(
                                "192.0.2.2", 7946, original_path, output)
                    self.assertFalse(output.exists())

    def test_file_migration_preflight_rejects_invalid_backup_before_contact(self):
        with tempfile.TemporaryDirectory() as folder:
            original_path = Path(folder) / "original.json"
            current_path = Path(folder) / "current.json"
            invalid = self.snapshot()
            image = bytearray.fromhex(invalid["eeprom_hex"])
            image[4:6] = image[2:4]
            invalid["eeprom_hex"] = image.hex()
            rotator_backup.write_backup(original_path, invalid)
            with mock.patch.object(rotator_backup, "read_legacy_rotator") as read:
                with self.assertRaisesRegex(ValueError, "Equal rotator ADC endpoints"):
                    eeprom_restore.prepare_rotator_file_migration(
                        "192.0.2.2", 7946, original_path, current_path)
            read.assert_not_called()
            self.assertFalse(current_path.exists())

    def test_file_migration_preflight_gui_is_read_only(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            original_path = Path(folder) / "original.json"
            current_path = Path(folder) / "current.json"
            original = self.snapshot()
            rotator_backup.write_backup(original_path, original)
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(rotator_backup_gui.filedialog, "askopenfilename", return_value=str(original_path)),
                  mock.patch.object(rotator_backup_gui.filedialog, "asksaveasfilename", return_value=str(current_path)),
                  mock.patch.object(rotator_backup_gui.messagebox, "askyesno", return_value=True),
                  mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(rotator_backup_gui.tk, "Label"),
                  mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=original),
                  mock.patch.object(rotator_backup_gui.messagebox, "showinfo") as info,
                  mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
                rotator_backup_gui.prepare_file_migration(None, "192.0.2.2", 7946)
                self.assertEqual(rotator_backup.read_backup(current_path)["snapshot"], original)
                self.assertIn("No migration or restore was performed", info.call_args.args[1])
                error.assert_not_called()
                rotator_backup_gui.prepare_file_migration(None, "192.0.2.2", 7946)
                self.assertIn("Preflight failed", error.call_args.args[1])

    def test_file_migration_gui_requires_second_confirmation(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            original_path = Path(folder) / "original.json"
            original = self.snapshot()
            rotator_backup.write_backup(original_path, original)
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(rotator_backup_gui.filedialog, "askopenfilename", return_value=str(original_path)),
                  mock.patch.object(rotator_backup_gui.filedialog, "asksaveasfilename") as save,
                  mock.patch.object(rotator_backup_gui.messagebox, "askyesno") as confirm,
                  mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(rotator_backup_gui.tk, "Label"),
                  mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup, "read_legacy_rotator", return_value=original),
                  mock.patch.object(rotator_backup_gui.rotator_migration, "migrate", return_value=original) as migrate,
                  mock.patch.object(rotator_backup_gui.messagebox, "showinfo") as info,
                  mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
                save.return_value = str(Path(folder) / "cancelled.json")
                confirm.side_effect = [True, False]
                rotator_backup_gui.prepare_file_migration(None, "192.0.2.2", 7946, migrate=True)
                self.assertTrue(Path(save.return_value).exists())
                migrate.assert_not_called()
                save.return_value = str(Path(folder) / "confirmed.json")
                confirm.side_effect = [True, True]
                rotator_backup_gui.prepare_file_migration(None, "192.0.2.2", 7946, migrate=True)
                self.assertEqual(rotator_backup.read_backup(save.return_value)["snapshot"], original)
                migrate.assert_called_once_with("192.0.2.2", 7946, str(original_path),
                                               save.return_value, confirmed=True,
                                               original_snapshot=original, saved_snapshot=original)
                self.assertIn("matching the verified backup", info.call_args.args[1])
                error.assert_not_called()

    def test_file_restore_gui_requires_second_confirmation(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            candidate_path = Path(folder) / "candidate.json"
            original = self.snapshot()
            rotator_backup.write_backup(candidate_path, original)
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(rotator_backup_gui.filedialog, "askopenfilename", return_value=str(candidate_path)),
                  mock.patch.object(rotator_backup_gui.filedialog, "asksaveasfilename") as save,
                  mock.patch.object(rotator_backup_gui.messagebox, "askyesno") as confirm,
                  mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(rotator_backup_gui.tk, "Label"),
                  mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup, "read_ready_rotator", return_value=original),
                  mock.patch.object(rotator_backup_gui.rotator_file_restore, "restore", return_value=original) as restore,
                  mock.patch.object(rotator_backup_gui.messagebox, "showinfo") as info,
                  mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
                save.return_value = str(Path(folder) / "cancelled.json")
                confirm.side_effect = [True, False]
                rotator_backup_gui.restore_file(None, "192.0.2.2", 7946)
                self.assertEqual(rotator_backup.read_backup(save.return_value)["snapshot"], original)
                restore.assert_not_called()
                save.return_value = str(Path(folder) / "confirmed.json")
                confirm.side_effect = [True, True]
                rotator_backup_gui.restore_file(None, "192.0.2.2", 7946)
                restore.assert_called_once_with("192.0.2.2", 7946, str(candidate_path),
                                               save.return_value, confirmed=True, candidate_snapshot=original,
                                               before_snapshot=original, history_version=None)
                self.assertIn("matching the selected backup", info.call_args.args[1])
                error.assert_not_called()

    def test_file_rollback_gui_saves_selected_history_and_requires_confirmation(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            current = self.snapshot()
            candidate = dict(current, eeprom_hex="4700" + current["eeprom_hex"][4:])
            paths = [str(Path(folder) / f"{name}.json") for name in
                     ("cancel-history", "cancel-before", "history", "before")]
            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(rotator_backup_gui.simpledialog, "askinteger", return_value=3),
                  mock.patch.object(rotator_backup_gui.filedialog, "asksaveasfilename", side_effect=paths),
                  mock.patch.object(rotator_backup_gui.messagebox, "askyesno") as confirm,
                  mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(rotator_backup_gui.tk, "Label"),
                  mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup, "read_ready_rotator", return_value=current),
                  mock.patch.object(rotator_backup, "read_history_rotator", return_value=candidate),
                  mock.patch.object(rotator_backup_gui.rotator_file_restore, "restore", return_value=candidate) as restore,
                  mock.patch.object(rotator_backup_gui.messagebox, "showinfo"),
                  mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
                confirm.side_effect = [True, False]
                rotator_backup_gui.rollback_file(None, "192.0.2.2", 7946)
                self.assertEqual(rotator_backup.read_backup(paths[0])["snapshot"], candidate)
                self.assertEqual(rotator_backup.read_backup(paths[1])["snapshot"], current)
                restore.assert_not_called()
                confirm.side_effect = [True, True]
                rotator_backup_gui.rollback_file(None, "192.0.2.2", 7946)
                restore.assert_called_once_with("192.0.2.2", 7946, paths[2], paths[3], confirmed=True,
                                               candidate_snapshot=candidate, before_snapshot=current,
                                               history_version=3)
                self.assertIn(candidate["eeprom_hex"], confirm.call_args.args[1])
                error.assert_not_called()

    def test_manual_recovery_gui_requires_confirmation_and_binds_operation(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        progress = mock.Mock()
        progress.after.side_effect = lambda delay, callback: callback()
        snapshot = self.snapshot()
        with (mock.patch.object(rotator_backup_gui.simpledialog, "askstring", return_value="KEEP_NEW"),
              mock.patch.object(rotator_backup_gui.messagebox, "askyesno", return_value=False),
              mock.patch.object(rotator_backup_gui.rotator_config_recovery, "recover") as recover,
              mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
            rotator_backup_gui.manual_recovery(None, "192.0.2.2", 7946)
            recover.assert_not_called()
            error.assert_not_called()

        with (mock.patch.object(rotator_backup_gui.simpledialog, "askstring", return_value="REPAIR"),
              mock.patch.object(rotator_backup_gui.simpledialog, "askinteger", return_value=3),
              mock.patch.object(rotator_backup_gui.messagebox, "askyesno", return_value=True),
              mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
              mock.patch.object(rotator_backup_gui.tk, "Label"),
              mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
              mock.patch.object(rotator_backup_gui.rotator_config_recovery, "recover",
                                return_value=snapshot) as recover,
              mock.patch.object(rotator_backup_gui.messagebox, "showinfo") as info,
              mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
            rotator_backup_gui.manual_recovery(None, "192.0.2.2", 7946)
            recover.assert_called_once_with("192.0.2.2", 7946, "REPAIR_V3", confirmed=True)
            self.assertIn(snapshot["eeprom_hex"], info.call_args.args[1])
            error.assert_not_called()

    def test_rollback_preflight_reports_both_paths_if_before_save_fails(self):
        class InlineThread:
            def __init__(self, target, daemon):
                self.target = target

            def start(self):
                self.target()

            def is_alive(self):
                return False

        with tempfile.TemporaryDirectory() as folder:
            candidate_path = str(Path(folder) / "history.json")
            before_path = str(Path(folder) / "before.json")
            snapshot = self.snapshot()
            write_backup = rotator_backup.write_backup

            def save(path, image):
                if path == before_path:
                    raise OSError("before-image save failed")
                write_backup(path, image)

            progress = mock.Mock()
            progress.after.side_effect = lambda delay, callback: callback()
            with (mock.patch.object(rotator_backup_gui.simpledialog, "askinteger", return_value=1),
                  mock.patch.object(rotator_backup_gui.filedialog, "asksaveasfilename",
                                    side_effect=[candidate_path, before_path]),
                  mock.patch.object(rotator_backup_gui.messagebox, "askyesno", return_value=True),
                  mock.patch.object(rotator_backup_gui.tk, "Toplevel", return_value=progress),
                  mock.patch.object(rotator_backup_gui.tk, "Label"),
                  mock.patch.object(rotator_backup_gui.threading, "Thread", InlineThread),
                  mock.patch.object(rotator_backup, "read_ready_rotator", return_value=snapshot),
                  mock.patch.object(rotator_backup, "read_history_rotator", return_value=snapshot),
                  mock.patch.object(rotator_backup, "write_backup", side_effect=save),
                  mock.patch.object(rotator_backup_gui.rotator_file_restore, "restore") as restore,
                  mock.patch.object(rotator_backup_gui.messagebox, "showerror") as error):
                rotator_backup_gui.rollback_file(None, "192.0.2.2", 7946)
            self.assertEqual(rotator_backup.read_backup(candidate_path)["snapshot"], snapshot)
            self.assertIn(candidate_path, error.call_args.args[1])
            self.assertIn(before_path, error.call_args.args[1])
            self.assertIn("incomplete or unverified", error.call_args.args[1])
            restore.assert_not_called()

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
