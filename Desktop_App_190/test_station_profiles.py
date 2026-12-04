import os
from pathlib import Path
import tempfile
import unittest

import station_profiles


class StationProfileTests(unittest.TestCase):
    def test_sample_profiles_and_round_trip(self):
        with tempfile.TemporaryDirectory() as folder:
            station_profiles.ensure_sample_profiles(folder)
            paths = station_profiles.list_profiles(folder)
            stems = [Path(p).stem for p in paths]
            self.assertEqual(stems, ["cabinet_188", "k3_2m_190"])

            cab = station_profiles.load_profile(
                station_profiles.resolve_profile_path("cabinet_188", folder))
            self.assertEqual(cab["meter_id"], "100")
            self.assertEqual(cab["meter_ip"], "192.168.2.188")
            self.assertEqual(cab["hide_power_info"], 2)
            self.assertFalse(cab["rotor_enable"])

            k3 = station_profiles.load_profile(
                station_profiles.resolve_profile_path("k3_2m_190", folder))
            self.assertEqual(k3["meter_id"], "101")
            self.assertEqual(k3["meter_ip"], "192.168.2.190")
            self.assertEqual(k3["hide_power_info"], 1)
            self.assertTrue(k3["rotor_enable"])

    def test_validation_rejects_invalid_fields(self):
        with self.assertRaisesRegex(ValueError, "Meter ID"):
            station_profiles.normalize_profile({"meter_id": "99"})
        with self.assertRaisesRegex(ValueError, "IPv4"):
            station_profiles.normalize_profile({"meter_ip": "999.1.1.1"})
        with self.assertRaisesRegex(ValueError, "Power display mode"):
            station_profiles.normalize_profile({"hide_power_info": 5})
        with self.assertRaisesRegex(ValueError, "UDP port"):
            station_profiles.normalize_profile({"wsjtx_port": 70000})

    def test_cli_parsing_supports_profile_and_legacy_positional_args(self):
        with tempfile.TemporaryDirectory() as folder:
            station_profiles.ensure_sample_profiles(folder)
            res = station_profiles.parse_cli_args(
                ["pyRFPowerMeter.py", "--profile", "cabinet_188", "HIDE"], folder)
            self.assertTrue(res["profile_path"].endswith("cabinet_188.json"))
            self.assertTrue(res["hide_titlebar"])
            self.assertIsNone(res["port"])

            legacy = station_profiles.parse_cli_args(
                ["pyRFPowerMeter.py", "UDP", "101", "HIDE"], folder)
            self.assertIsNone(legacy["profile_path"])
            self.assertEqual(legacy["port"], "UDP")
            self.assertEqual(legacy["meter_id"], "101")
            self.assertTrue(legacy["hide_titlebar"])

    def test_per_profile_window_position_paths_are_distinct(self):
        p1 = station_profiles.profile_window_position_path("/app", "/app/profiles/cabinet_188.json")
        p2 = station_profiles.profile_window_position_path("/app", "/app/profiles/k3_2m_190.json")
        self.assertNotEqual(p1, p2)
        self.assertTrue(p1.endswith("pyRFPowerMeter_window_cabinet_188.json"))
        self.assertTrue(p2.endswith("pyRFPowerMeter_window_k3_2m_190.json"))


if __name__ == "__main__":
    unittest.main()
