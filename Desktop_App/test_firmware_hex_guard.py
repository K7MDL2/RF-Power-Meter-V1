import contextlib
import io
import tempfile
import unittest
from pathlib import Path

import firmware_hex_guard


def record(kind, address=0, data=b""):
    body = bytes((len(data), address >> 8, address & 0xff, kind)) + data
    return ":" + (body + bytes((-sum(body) & 0xff,))).hex().upper()


class FirmwareHexGuardTests(unittest.TestCase):
    def check(self, lines):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "firmware.hex"
            path.write_text("\n".join(lines) + "\n", encoding="ascii")
            return firmware_hex_guard.check_hex(path)

    def test_accepts_records_below_boundary(self):
        lines = [record(4, data=b"\x60\x73"), record(0, 0xfffe, b"\x01\x02"),
                 record(5, data=b"\x60\x00\x10\x00"), record(1)]
        result = self.check(lines)
        self.assertEqual(result["first_address"], 0x6073fffe)
        self.assertEqual(result["end_address"], 0x60740000)
        self.assertEqual(result["data_bytes"], 2)

    def test_rejects_recovery_overlap_or_other_address_spaces(self):
        for high, address, data in ((0x6074, 0, b"\x01"),
                                    (0x6073, 0xffff, b"\x01\x02"),
                                    (0x5fff, 0xffff, b"\x01"),
                                    (0x607c, 0, b"\x01")):
            with self.subTest(high=high, address=address), self.assertRaises(ValueError):
                self.check([record(4, data=high.to_bytes(2, "big")),
                            record(0, address, data), record(1)])

    def test_rejects_bad_checksum_invalid_structure_and_incomplete_file(self):
        valid = record(0, 0, b"\x01")
        for lines in (
            [record(4, data=b"\x60\x00"), valid[:-2] + "00", record(1)],
            [record(4, 1, b"\x60\x00"), valid, record(1)],
            [record(4, data=b"\x60"), valid, record(1)],
            [record(4, data=b"\x60\x00"), valid],
            [record(4, data=b"\x60\x00"), valid, record(1), record(1)],
            [record(4, data=b"\x60\x00"), record(1)],
            [record(4, data=b"\x60\x00"), ":0100000001", record(1)],
            [record(4, data=b"\x60\x00"), valid, record(6), record(1)],
        ):
            with self.subTest(lines=lines), self.assertRaises(ValueError):
                self.check(lines)

    def test_segment_address_records_are_checked(self):
        with self.assertRaises(ValueError):
            self.check([record(2, data=b"\xff\xff"), record(0, 0, b"\x01"), record(1)])

    def test_cli_reports_failure_and_limits_of_success(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "firmware.hex"
            path.write_text("\n".join([record(4, data=b"\x60\x00"),
                                       record(0, 0, b"\x01"), record(1)]) + "\n", encoding="ascii")
            with contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(firmware_hex_guard.main([str(path)]), 0)
            self.assertIn("not firmware verification or authorization", output.getvalue())
            path.write_text(record(1) + "\n", encoding="ascii")
            with contextlib.redirect_stderr(io.StringIO()) as error:
                self.assertEqual(firmware_hex_guard.main([str(path)]), 1)
            self.assertIn("check failed", error.getvalue())


if __name__ == "__main__":
    unittest.main()
