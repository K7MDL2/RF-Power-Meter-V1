import unittest

import device_features


class DeviceFeaturesTests(unittest.TestCase):
    def test_parse_meter_features_response(self):
        raw = (
            "RFPM_FEATURES_V1,OK,meter,flags=0023,otrsp=12060,rotctld=4533,"
            "tci=50001,pwd_changed=0,serials=Serial=RFWM_Serial (Meter Data & Cmds);"
            "SerialUSB1=DBG_Serial (Debug Console);SerialUSB2=OTRSP_Serial (N1MM+ OTRSP)"
        )
        parsed = device_features.parse_features_response(raw)
        self.assertEqual(parsed["device"], "meter")
        self.assertEqual(parsed["flags"], 0x0023)
        self.assertEqual(parsed["otrsp"], 12060)
        self.assertEqual(parsed["rotctld"], 4533)
        self.assertEqual(parsed["tci"], 50001)
        self.assertEqual(parsed["pwd_changed"], 0)
        self.assertEqual(len(parsed["serials"]), 3)
        self.assertIn("OTRSP_Serial", parsed["serials"][2])

    def test_parse_rotator_features_response(self):
        raw = (
            "RFPM_FEATURES_V1,OK,rotator,flags=0059,otrsp=12060,rotctld=4533,"
            "tci=50001,pwd_changed=1,serials=Serial=Debug Console (115200);"
            "SerialUSB1=GS232/EasyComm II (9600);SerialUSB2=Unused"
        )
        parsed = device_features.parse_features_response(raw)
        self.assertEqual(parsed["device"], "rotator")
        self.assertTrue(parsed["flags"] & device_features.FEAT_WEB_ENABLE)
        self.assertTrue(parsed["flags"] & device_features.FEAT_SERIAL_PROTO_ENABLE)
        self.assertTrue(parsed["flags"] & device_features.FEAT_ROTCTLD_ENABLE)
        self.assertEqual(parsed["pwd_changed"], 1)

    def test_parse_error_rejected(self):
        with self.assertRaises(ValueError):
            device_features.parse_features_response("RFPM_FEATURES_V1,ERROR")

    def test_set_features_validates_port_range(self):
        with self.assertRaises(ValueError):
            device_features.set_features("127.0.0.1", 7941, 1, otrsp_port=80)


if __name__ == "__main__":
    unittest.main()
