import socket
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock
import zlib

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
