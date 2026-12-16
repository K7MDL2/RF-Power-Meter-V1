import socket
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock
import zlib

import eeprom_restore
import meter_backup
import meter_config_recovery
import meter_file_backup
import meter_file_restore
import meter_migration


def valid_meter_image(meter_id=101):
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
    image[14] = meter_id
    image[16:23] = b"CALL123"
    return bytes(image)


def sign(body):
    return f"{body},{zlib.crc32(body.encode('ascii')):08x}".encode("ascii")


class MeterFileMaintenanceTests(unittest.TestCase):
    HWID = "04e9e5010203"

    def _legacy_snapshot(self, image):
        return {
            "device": "meter", "layout": "meter-v1",
            "firmware": "3.0.0-file-dev1", "hardware_id": self.HWID,
            "eeprom_offset": 0, "eeprom_hex": image.hex(),
        }

    def _file_snapshot(self, image):
        return {
            "device": "meter", "layout": "meter-file-v1",
            "firmware": "3.0.0-file-dev1", "hardware_id": self.HWID,
            "image_hex": image.hex(),
        }

    def test_migration_happy_path_and_ack(self):
        image = valid_meter_image(101)
        legacy = self._legacy_snapshot(image)
        active = self._file_snapshot(image)
        received = []
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            pkt, addr = server.recvfrom(512)
            text = pkt.decode("ascii").strip()
            received.append(text)
            fields = text.split(",")
            nonce = fields[1]
            server.sendto(sign(f"RFPM_METER_MIGRATE_V1,{nonce},{self.HWID},IMPORTED_ACK"), addr)
            ack, addr2 = server.recvfrom(512)
            received.append(ack.decode("ascii"))
            server.sendto(ack + b",ACCEPTED", addr2)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as folder:
                p1 = Path(folder) / "orig.json"
                p2 = Path(folder) / "curr.json"
                meter_backup.write_backup(p1, legacy)
                meter_backup.write_backup(p2, legacy)
                with (mock.patch.object(meter_file_backup, "read_legacy_meter", return_value=legacy),
                      mock.patch.object(meter_file_backup, "verify_active_configuration", return_value=active)):
                    result = meter_migration.migrate(
                        "127.0.0.1", server.getsockname()[1], p1, p2,
                        confirmed=True, original_snapshot=legacy, saved_snapshot=legacy)
                self.assertEqual(result, active)
        finally:
            thread.join(timeout=5)
            server.close()
        self.assertEqual(len(received), 2)
        self.assertTrue(received[0].startswith("RFPM_METER_MIGRATE_V1,"))
        self.assertTrue(received[1].startswith("RFPM_MAINT_ACK_V1,"))

    def test_migration_requires_confirmation(self):
        with self.assertRaisesRegex(ValueError, "Explicit migration confirmation"):
            meter_migration.migrate("127.0.0.1", 7941, "a.json", "b.json", confirmed=False)

    def test_migration_sanitizes_nan_zero_slopes_and_uninitialized_bands(self):
        dirty = bytearray(valid_meter_image(100))
        # Band 2 reflected slope = 0.0 (offset 64 + 2*40 + 28 = 0x00ac)
        struct.pack_into("<f", dirty, 64 + 2 * 40 + 28, 0.0)
        # Band 11..20 filled with 0xFF (unterminated name + NaN floats, older 11-band layout)
        for band in range(11, 21):
            base = 64 + band * 40
            dirty[base:base + 36] = b"\xff" * 36
        # Out-of-range selected band and corrupt numeric field
        dirty[3] = 25
        dirty[27:31] = b"\xff\xff\xff\xff"

        raw = bytes(dirty)
        with self.assertRaises(ValueError):
            eeprom_restore.validate_candidate_image("meter", raw)

        sanitized, repairs = eeprom_restore.sanitize_legacy_meter_image(raw)
        self.assertGreater(len(repairs), 0)
        eeprom_restore.validate_candidate_image("meter", sanitized)
        self.assertEqual(sanitized[3], 0)
        self.assertEqual(sanitized[27:31], b"1.00")
        self.assertEqual(sanitized[64 + 11 * 40:64 + 11 * 40 + 7], b"UNUSED\x00")
        self.assertAlmostEqual(struct.unpack_from("<f", sanitized, 64 + 2 * 40 + 28)[0], -0.025, places=6)
        self.assertEqual(struct.unpack_from("<f", sanitized, 64 + 11 * 40 + 12)[0], 0.0)

        # Uninitialized EEPROM (byte 0 != 'G') must still be rejected
        blank = bytearray(raw)
        blank[0] = 0xFF
        sanitized_blank, blank_repairs = eeprom_restore.sanitize_legacy_meter_image(bytes(blank))
        self.assertEqual(blank_repairs, [])
        with self.assertRaises(ValueError):
            eeprom_restore.validate_candidate_image("meter", sanitized_blank)

        # End-to-end migration sends raw CRC and verifies active file against sanitized bytes
        legacy = self._legacy_snapshot(raw)
        active = self._file_snapshot(sanitized)
        received = []
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            pkt, addr = server.recvfrom(512)
            text = pkt.decode("ascii").strip()
            received.append(text)
            nonce = text.split(",")[1]
            server.sendto(sign(f"RFPM_METER_MIGRATE_V1,{nonce},{self.HWID},IMPORTED_ACK"), addr)
            ack, addr2 = server.recvfrom(512)
            server.sendto(ack + b",ACCEPTED", addr2)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as folder:
                p1 = Path(folder) / "orig.json"
                p2 = Path(folder) / "curr.json"
                meter_backup.write_backup(p1, legacy)
                meter_backup.write_backup(p2, legacy)
                with (mock.patch.object(meter_file_backup, "read_legacy_meter", return_value=legacy),
                      mock.patch.object(meter_file_backup, "verify_active_configuration", return_value=active) as verify):
                    result = meter_migration.migrate(
                        "127.0.0.1", server.getsockname()[1], p1, p2,
                        confirmed=True, original_snapshot=legacy, saved_snapshot=legacy)
                self.assertEqual(result, active)
                verify.assert_called_once_with(
                    "127.0.0.1", server.getsockname()[1], self.HWID, sanitized.hex())
        finally:
            thread.join(timeout=5)
            server.close()
        expected_raw_crc = f"{zlib.crc32(raw):08x}"
        self.assertEqual(received[0].split(",")[3], expected_raw_crc)

    def test_file_restore_sanitizes_legacy_backup_with_nan_and_zero_slopes(self):
        dirty = bytearray(valid_meter_image(100))
        struct.pack_into("<f", dirty, 64 + 2 * 40 + 28, 0.0)
        for band in range(11, 21):
            base = 64 + band * 40
            dirty[base:base + 36] = b"\xff" * 36
        raw = bytes(dirty)
        expected_sanitized, expected_repairs = eeprom_restore.sanitize_legacy_meter_image(raw)
        self.assertGreater(len(expected_repairs), 0)

        before_img = valid_meter_image(101)
        before_snap = self._file_snapshot(before_img)
        legacy_snap = self._legacy_snapshot(raw)
        assembled = bytearray(904)
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            while True:
                pkt, addr = server.recvfrom(512)
                text = pkt.decode("ascii").strip()
                if text.startswith("RFPM_MAINT_ACK_V1,"):
                    server.sendto(pkt + b",ACCEPTED", addr)
                    break
                fields = text.split(",")
                nonce = fields[1]
                if fields[2] == "CAP":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},CAPABLE"), addr)
                elif fields[2] == "CHUNK":
                    off = int(fields[3])
                    chunk = bytes.fromhex(fields[4])
                    assembled[off:off + len(chunk)] = chunk
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},ACK"), addr)
                elif fields[3] == "BEGIN":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},READY"), addr)
                elif fields[3] == "COMMIT":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},RESTORED_ACK"), addr)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as folder:
                legacy_path = Path(folder) / "legacy.json"
                before_path = Path(folder) / "before.json"
                meter_backup.write_backup(legacy_path, legacy_snap)
                cand_with_repairs, repairs = meter_file_backup.read_validated_candidate(
                    legacy_path, return_repairs=True)
                self.assertEqual(len(repairs), len(expected_repairs))
                self.assertEqual(cand_with_repairs["image_hex"], expected_sanitized.hex())

                with mock.patch.object(meter_file_backup, "read_ready_meter_file", return_value=before_snap):
                    cand, bef = meter_file_restore.prepare(
                        "127.0.0.1", server.getsockname()[1], legacy_path, before_path)
                expected_active = self._file_snapshot(expected_sanitized)
                with (mock.patch.object(meter_file_backup, "read_ready_meter_file", return_value=before_snap),
                      mock.patch.object(meter_file_backup, "verify_active_configuration", return_value=expected_active) as verify):
                    result = meter_file_restore.restore(
                        "127.0.0.1", server.getsockname()[1], legacy_path, before_path,
                        confirmed=True, candidate_snapshot=cand, before_snapshot=bef)
                self.assertEqual(result, expected_active)
                verify.assert_called_once_with(
                    "127.0.0.1", server.getsockname()[1], self.HWID, expected_sanitized.hex())
        finally:
            thread.join(timeout=5)
            server.close()
        self.assertEqual(bytes(assembled), expected_sanitized)

    def test_snapshot_retries_transient_busy_and_confirms_close(self):
        img = valid_meter_image(101)
        events = []
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            busy_sent = False
            while True:
                pkt, addr = server.recvfrom(512)
                fields = pkt.decode("ascii").strip().split(",")
                cmd, nonce = fields[1], fields[2]
                events.append(cmd)
                if cmd == "START" and not busy_sent:
                    busy_sent = True
                    server.sendto(sign(f"RFPM_METER_V1,{nonce},BUSY"), addr)
                elif cmd == "START":
                    server.sendto(sign(f"RFPM_METER_V1,{nonce},READY"), addr)
                elif cmd == "GET":
                    off = int(fields[3])
                    chunk = img[off:off + meter_backup.CHUNK_SIZE].hex()
                    server.sendto(sign(
                        f"RFPM_METER_V1,{nonce},DATA,meter-file-v1,3.2.3-file-dev1,{self.HWID},904,{off},{chunk}"
                    ), addr)
                elif cmd == "CLOSE":
                    server.sendto(sign(f"RFPM_METER_V1,{nonce},CLOSED"), addr)
                    break

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with mock.patch.object(meter_backup.time, "sleep"):
                snap = meter_file_backup.read_meter_file("127.0.0.1", server.getsockname()[1])
        finally:
            thread.join(timeout=5)
            server.close()
        self.assertEqual(snap["image_hex"], img.hex())
        self.assertEqual(events[:2], ["START", "START"])
        self.assertEqual(events[-1], "CLOSE")

    def test_legacy_11band_remaps_hf_to_160m_10m_and_vhf_to_6m_3cm(self):
        legacy = bytearray(valid_meter_image(100))
        legacy[3] = 2  # old slot 2 = 144MHz -> should remap to slot 12 = 2M
        old_names = (b"HF", b"50MHz", b"144MHz", b"222MHz", b"432MHz",
                     b"902MHz", b"1296MHz", b"2.3GHz", b"3.4GHz", b"5.7GHz", b"10GHz")
        for idx, name in enumerate(old_names):
            base = 64 + idx * 40
            slp_r = 0.0 if idx == 2 else -0.02 - idx * 0.001
            struct.pack_into("<12s6f4B", legacy, base, name,
                             50.0 + idx, -0.021, 0.5, 51.0 + idx, slp_r, 0.6,
                             0x10 + idx, 0x20 + idx, 0x30 + idx, 0x40 + idx)
        for band in range(11, 21):
            base = 64 + band * 40
            legacy[base:base + 36] = b"\xff" * 36

        sanitized, repairs = eeprom_restore.sanitize_legacy_meter_image(bytes(legacy))
        eeprom_restore.validate_candidate_image("meter", sanitized)
        self.assertEqual(sanitized[3], 12)  # 2M
        # Slots 1..10 (160M..10M) get HF (slot 0) calibration and decoder values
        hf_data = sanitized[64 + 12:64 + 40]
        expected_hf_names = (b"160M", b"80M", b"60M", b"40M", b"30M",
                             b"20M", b"17M", b"15M", b"12M", b"10M")
        for i, expected_name in enumerate(expected_hf_names):
            base = 64 + (1 + i) * 40
            self.assertEqual(sanitized[base:base + 12].split(b"\0", 1)[0], expected_name)
            self.assertEqual(sanitized[base + 12:base + 40], hf_data)
        # Slots 11..20 (6M..3cm) get old slots 1..10 (50MHz..10GHz), with 144MHz zero slope repaired
        expected_vhf_names = (b"6M", b"2M", b"1.25M", b"70cm", b"33cm",
                              b"23cm", b"13cm", b"9cm", b"6cm", b"3cm")
        for i, expected_name in enumerate(expected_vhf_names):
            base = 64 + (11 + i) * 40
            self.assertEqual(sanitized[base:base + 12].split(b"\0", 1)[0], expected_name)
            att_f = struct.unpack_from("<f", sanitized, base + 12)[0]
            self.assertAlmostEqual(att_f, 50.0 + (1 + i), places=4)
        # Old slot 2 (144MHz) zero reflected slope is now repaired at slot 12 (2M)
        self.assertAlmostEqual(struct.unpack_from("<f", sanitized, 64 + 12 * 40 + 28)[0], -0.025, places=6)

    def test_chunked_file_restore_and_ack(self):
        before_img = valid_meter_image(101)
        cand_img = valid_meter_image(109)
        before_snap = self._file_snapshot(before_img)
        cand_snap = self._file_snapshot(cand_img)
        assembled = bytearray(904)
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            while True:
                pkt, addr = server.recvfrom(512)
                text = pkt.decode("ascii").strip()
                if text.startswith("RFPM_MAINT_ACK_V1,"):
                    server.sendto(pkt + b",ACCEPTED", addr)
                    break
                fields = text.split(",")
                nonce = fields[1]
                if fields[2] == "CAP":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},CAPABLE"), addr)
                elif fields[2] == "CHUNK":
                    off = int(fields[3])
                    data = bytes.fromhex(fields[4])
                    assembled[off:off + len(data)] = data
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},ACK"), addr)
                elif fields[3] == "BEGIN":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},READY"), addr)
                elif fields[3] == "COMMIT":
                    server.sendto(sign(f"RFPM_METER_RESTORE_V1,{nonce},{self.HWID},RESTORED_ACK"), addr)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as folder:
                cand_path = Path(folder) / "cand.json"
                before_path = Path(folder) / "before.json"
                meter_file_backup.write_backup(cand_path, cand_snap)
                with (mock.patch.object(meter_file_backup, "read_ready_meter_file", return_value=before_snap),
                      mock.patch.object(meter_file_backup, "verify_active_configuration", return_value=cand_snap)):
                    c_out, b_out = meter_file_restore.prepare(
                        "127.0.0.1", server.getsockname()[1], cand_path, before_path)
                    res = meter_file_restore.restore(
                        "127.0.0.1", server.getsockname()[1], cand_path, before_path,
                        confirmed=True, candidate_snapshot=c_out, before_snapshot=b_out)
                self.assertEqual(res, cand_snap)
                self.assertEqual(bytes(assembled), cand_img)
        finally:
            thread.join(timeout=5)
            server.close()

    def test_config_recovery_repair_and_ack(self):
        repaired_snap = self._file_snapshot(valid_meter_image(101))
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(4)

        def respond():
            while True:
                pkt, addr = server.recvfrom(512)
                text = pkt.decode("ascii").strip()
                if text.startswith("RFPM_MAINT_ACK_V1,"):
                    server.sendto(pkt + b",ACCEPTED", addr)
                    break
                fields = text.split(",")
                nonce = fields[1]
                if fields[2] == "CAP":
                    server.sendto(sign(f"RFPM_CONFIG_RECOVERY_V1,{nonce},{self.HWID},CAPABLE"), addr)
                elif fields[3] == "REPAIR_V1":
                    server.sendto(sign(f"RFPM_CONFIG_RECOVERY_V1,{nonce},{self.HWID},RECOVERED_ACK"), addr)

        thread = threading.Thread(target=respond)
        thread.start()
        try:
            with (mock.patch.object(meter_config_recovery.recovery_status, "read_status",
                                    return_value={"layout": "meter-v1", "hardware_id": self.HWID,
                                                  "state": "INVALID_IMAGE"}),
                  mock.patch.object(meter_config_recovery, "_verify_recovery", return_value=repaired_snap)):
                res = meter_config_recovery.recover(
                    "127.0.0.1", server.getsockname()[1], "REPAIR_V1", confirmed=True)
            self.assertEqual(res, repaired_snap)
        finally:
            thread.join(timeout=5)
            server.close()

    def test_config_recovery_rejects_invalid_op_and_ready_state(self):
        with self.assertRaisesRegex(ValueError, "Invalid recovery operation"):
            meter_config_recovery.recover("127.0.0.1", 7941, "BAD_OP", confirmed=True)
        with mock.patch.object(meter_config_recovery.recovery_status, "read_status",
                               return_value={"layout": "meter-v1", "hardware_id": self.HWID,
                                             "state": "READY"}):
            with self.assertRaisesRegex(ValueError, "does not require manual recovery"):
                meter_config_recovery.recover("127.0.0.1", 7941, "KEEP_NEW", confirmed=True)


if __name__ == "__main__":
    unittest.main()
