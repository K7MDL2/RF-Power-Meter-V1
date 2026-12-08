import socket
import threading
import time
import tkinter as tk
import unittest
from unittest import mock

import meter_backup_gui
import meter_panel
import meter_session


class MeterSessionTests(unittest.TestCase):
    def test_telemetry_state_parses_all_message_types_and_ignores_wrong_id(self):
        st = meter_session.MeterTelemetryState("101")
        st.feed_text("100,170,40M,50.0,30.0,100.0,1.0,1.2\r\n")
        self.assertFalse(st.snapshot()["connected"])

        st.feed_text("101,170,20M,47.00,27.00,50.1,0.5,1.2\r\n")
        st.feed_text("101,171,28.4,13.8,4.2,76.5\r\n")
        st.feed_text("101,172,1,2,3,4,5,060,255,1,0,1,0,1,0,1,2\r\n")
        st.feed_text("101,173,PTT,1\r\n")
        snap = st.snapshot()
        self.assertTrue(snap["connected"])
        self.assertEqual(snap["band"], "20M")
        self.assertAlmostEqual(snap["fwd_w"], 50.1)
        self.assertAlmostEqual(snap["swr"], 1.2)
        self.assertAlmostEqual(snap["hv"], 28.4)
        self.assertTrue(snap["tx_active"])
        self.assertEqual(snap["decoder_seq"], 1)
        self.assertEqual(snap["decoder"]["port_a_pattern"], "255")
        self.assertEqual(snap["decoder"]["port_c_ptt"], 2)

        # Malformed 172 leaves previous decoder intact
        st.feed_text("101,172,bad,data\r\n")
        self.assertEqual(st.snapshot()["decoder_seq"], 1)

    def test_two_concurrent_sessions_are_isolated_and_preserve_fifo_commands(self):
        def make_fake_meter(meter_id, band_name):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("127.0.0.1", 0))
            sock.settimeout(0.2)
            received = []
            stop = threading.Event()

            def serve():
                while not stop.is_set():
                    try:
                        data, addr = sock.recvfrom(512)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    text = data.decode("ascii", errors="ignore").strip()
                    received.append(text)
                    if text in ("RFPM_SUBSCRIBE", "RFPM_KEEPALIVE"):
                        sock.sendto(
                            f"{meter_id},170,{band_name},40.0,20.0,10.0,0.1,1.1\r\n".encode("ascii"),
                            addr,
                        )
                    elif text.startswith(f"{meter_id},120,60,"):
                        sock.sendto(
                            f"{meter_id},172,0,2,2,2,2,10,20,30,40,0,0,0,0,0,0\r\n".encode("ascii"),
                            addr,
                        )
            t = threading.Thread(target=serve, daemon=True)
            t.start()
            return sock, received, stop, t

        s1, rx1, stop1, t1 = make_fake_meter("100", "40M")
        s2, rx2, stop2, t2 = make_fake_meter("101", "2M")
        sess1 = meter_session.MeterSession("127.0.0.1", s1.getsockname()[1], "100", "Cabinet")
        sess2 = meter_session.MeterSession("127.0.0.1", s2.getsockname()[1], "101", "K3 2M")
        try:
            sess1.start()
            sess2.start()
            # Queue back-to-back commands on sess1; verify FIFO delivery without overwriting
            sess1.send_command("64", "2")
            sess1.send_command("68", "254")
            self.assertTrue(sess1.request_decoder_values(timeout=1.0, retries=2))
            self.assertTrue(sess2.request_decoder_values(timeout=1.0, retries=2))

            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                if sess1.state.snapshot()["band"] == "40M" and sess2.state.snapshot()["band"] == "2M":
                    break
                time.sleep(0.02)
            self.assertEqual(sess1.state.snapshot()["band"], "40M")
            self.assertEqual(sess2.state.snapshot()["band"], "2M")
            idx64 = next(i for i, m in enumerate(rx1) if m.startswith("100,120,64,2"))
            idx68 = next(i for i, m in enumerate(rx1) if m.startswith("100,120,68,254"))
            self.assertLess(idx64, idx68)
        finally:
            sess1.stop()
            sess2.stop()
            stop1.set()
            stop2.set()
            s1.close()
            s2.close()
            t1.join(timeout=2)
            t2.join(timeout=2)

    def test_multi_meter_panels_route_backup_and_restore_to_their_own_targets(self):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display unavailable: {error}")
        root.withdraw()
        try:
            p1 = meter_panel.MeterPanelFrame(
                root,
                {"profile_name": "Cabinet", "meter_id": "100", "meter_ip": "192.168.2.188",
                 "meter_port": 7941, "hide_power_info": 2},
                start_session=False,
            )
            p2 = meter_panel.MeterPanelFrame(
                root,
                {"profile_name": "K3 2M", "meter_id": "101", "meter_ip": "192.168.2.190",
                 "meter_port": 7942, "hide_power_info": 1},
                start_session=False,
            )
            with (mock.patch.object(meter_backup_gui, "backup_meter_file") as b_file,
                  mock.patch.object(meter_backup_gui, "restore_meter_file") as r_file,
                  mock.patch.object(meter_backup_gui, "rollback_meter_file") as rb_file,
                  mock.patch.object(meter_backup_gui, "manual_recovery_meter") as rec_file,
                  mock.patch.object(meter_backup_gui, "backup_meter") as b_leg,
                  mock.patch.object(meter_backup_gui, "migrate_meter_file") as mig_file):
                p1.backup_config()
                p2.backup_config()
                p1.restore_config()
                p2.rollback_history()
                p1.recover_config()
                p1.backup_legacy_eeprom()
                p2.migrate_eeprom()

                self.assertEqual(b_file.call_args_list, [
                    mock.call(root, "192.168.2.188", 7941),
                    mock.call(root, "192.168.2.190", 7942),
                ])
                r_file.assert_called_once_with(root, "192.168.2.188", 7941)
                rb_file.assert_called_once_with(root, "192.168.2.190", 7942)
                rec_file.assert_called_once_with(root, "192.168.2.188", 7941)
                b_leg.assert_called_once_with(root, "192.168.2.188", 7941)
                mig_file.assert_called_once_with(root, "192.168.2.190", 7942)
            p1.close()
            p2.close()
        finally:
            root.destroy()

    def test_legacy_udp_fanout_delivers_live_telemetry_to_matching_session_only(self):
        s_cab = meter_session.MeterSession("192.168.2.188", 7941, "100", "Cabinet")
        s_k3 = meter_session.MeterSession("192.168.2.190", 7941, "101", "K3 2M")
        meter_session.set_external_legacy_receiver(True)
        try:
            s_cab.start()
            s_k3.start()
            meter_session.dispatch_legacy_packet(
                "192.168.2.188",
                "100,170,2M,40.0,20.0,12.5,0.2,1.1\r\n100,171,28.1,13.6,3.4,71.2\r\n",
            )
            cab_snap = s_cab.state.snapshot()
            k3_snap = s_k3.state.snapshot()
            self.assertTrue(cab_snap["connected"])
            self.assertEqual(cab_snap["band"], "2M")
            self.assertAlmostEqual(cab_snap["hv"], 28.1)
            self.assertAlmostEqual(cab_snap["temp"], 71.2)
            self.assertFalse(k3_snap["connected"])
        finally:
            s_cab.stop()
            s_k3.stop()
            meter_session.set_external_legacy_receiver(False)

    def test_predefined_bands_cover_all_21_firmware_codes(self):
        codes = [code for _label, code in meter_panel.PREDEFINED_BANDS]
        self.assertEqual(len(codes), 21)
        self.assertEqual(codes, [str(c) for c in range(230, 251)])

    def test_open_panels_persisted_on_close_all_and_reopened_on_startup(self):
        import tempfile
        import station_profiles
        try:
            root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display unavailable: {error}")
        root.withdraw()
        try:
            with tempfile.TemporaryDirectory() as tmpdir:
                station_profiles.ensure_sample_profiles(tmpdir)
                p_path = station_profiles.resolve_profile_path("cabinet_188.json", tmpdir)
                prof = station_profiles.load_profile(p_path)
                win, sess = meter_panel.open_meter_panel(root, tmpdir, prof, p_path)
                win.withdraw()
                meter_panel.close_all_panels(tmpdir)
                self.assertFalse(win.winfo_exists())

                reopened = meter_panel.reopen_saved_panels(root, tmpdir)
                self.assertEqual(len(reopened), 1)
                r_win, _r_sess = reopened[0]
                r_win.withdraw()
                self.assertTrue(r_win.winfo_exists())
                # Closing individually then exiting should save empty list
                meter_panel._open_panels[0]["panel"].close()
                saved = meter_panel.save_open_panels(tmpdir)
                self.assertEqual(saved, [])
        finally:
            meter_panel.close_all_panels(tempfile.gettempdir())
            root.destroy()

    def test_cabinet_hf_band_resolves_to_primary_specific_hf_band(self):
        try:
            root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"Tk display unavailable: {exc}")
        root.withdraw()
        try:
            meter_panel.set_primary_band_provider(lambda: "40M")
            self.assertEqual(meter_panel.resolve_hf_display_band("HF"), "40M")
            self.assertEqual(meter_panel.resolve_hf_display_band("50MHz"), "50MHz")
            self.assertEqual(meter_panel.resolve_hf_display_band("144MHz"), "144MHz")

            # Primary on VHF/UHF or blank should not override HF
            meter_panel.set_primary_band_provider(lambda: "6M")
            self.assertEqual(meter_panel.resolve_hf_display_band("HF"), "HF")
            meter_panel.set_primary_band_provider(lambda: "")
            self.assertEqual(meter_panel.resolve_hf_display_band("HF"), "HF")

            # Cabinet panel displays resolved HF band while keeping VHF/UHF power NA
            meter_panel.set_primary_band_provider(lambda: "20M")
            prof = {
                "profile_name": "Cabinet", "meter_id": "100", "meter_ip": "192.168.2.188",
                "meter_port": 7943, "hide_power_info": 2,
            }
            panel = meter_panel.MeterPanelFrame(root, prof, start_session=False)
            panel.session.state.feed_text("100,170,HF,13.73,14.53,0.0,0.0,0.0\r\n")
            panel._refresh()
            self.assertEqual(panel.band_f.cget("text").strip(), "20M")
            self.assertEqual(panel.f_watts_a.cget("text").strip(), "NA")

            # Switching Cabinet to 144MHz shows 144MHz directly
            panel.session.state.feed_text("100,170,144MHz,40.0,10.0,10.0,0.0,1.1\r\n")
            panel._refresh()
            self.assertEqual(panel.band_f.cget("text").strip(), "144MHz")
            panel.close()
        finally:
            meter_panel.set_primary_band_provider(None)
            root.destroy()


if __name__ == "__main__":
    unittest.main()
