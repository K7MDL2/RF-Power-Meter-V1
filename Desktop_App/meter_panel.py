"""Reusable per-meter panel (docked or floating) matching the main meter bar look & feel."""

import json
import os
import time
import tkinter as tk
from tkinter import messagebox

import device_features
import meter_backup_gui
import meter_session
import station_profiles
import window_position


OPEN_PANELS_FILE = "pyRFPowerMeter_open_panels.json"
_open_panels = []  # list of {"window": tk.Toplevel, "panel": MeterPanelFrame, "key": str, "profile_ref": str}


PANEL_WIDTH = 624
PANEL_HEIGHT = 44

# All 21 predefined firmware bands (cmd 230..250 in RF_Wattmeter_Teensy41_PCB_V1.ino)
PREDEFINED_BANDS_HF = (
    ("HF", "230"),
    ("160M", "231"),
    ("80M", "232"),
    ("60M", "233"),
    ("40M", "234"),
    ("30M", "235"),
    ("20M", "236"),
    ("17M", "237"),
    ("15M", "238"),
    ("12M", "239"),
    ("10M", "240"),
)

PREDEFINED_BANDS_VHF_UHF = (
    ("6M (50)", "241"),
    ("2M (144)", "242"),
    ("1.25M (222)", "243"),
    ("70cm (432)", "244"),
    ("33cm (902)", "245"),
    ("23cm (1296)", "246"),
    ("13cm (2.3G)", "247"),
    ("9cm (3.4G)", "248"),
    ("6cm (5.7G)", "249"),
    ("3cm (10G)", "250"),
)

PREDEFINED_BANDS = PREDEFINED_BANDS_HF + PREDEFINED_BANDS_VHF_UHF

HF_SPECIFIC_BANDS = frozenset({
    "160M", "80M", "60M", "40M", "30M", "20M", "17M", "15M", "12M", "10M",
})

_primary_band_provider = None


def set_primary_band_provider(provider):
    """Register a callable returning the main window's live band string."""
    global _primary_band_provider
    _primary_band_provider = provider if callable(provider) else None


def is_specific_hf_band(band_name):
    return bool(band_name and band_name.strip().upper() in HF_SPECIFIC_BANDS)


def resolve_hf_display_band(raw_band, exclude_panel=None):
    """Resolve generic 'HF' to a peer meter's specific HF band (160M..10M) when available."""
    if not raw_band or raw_band.strip().upper() != "HF":
        return raw_band
    if callable(_primary_band_provider):
        try:
            primary = _primary_band_provider()
        except Exception:
            primary = ""
        if is_specific_hf_band(primary):
            return primary.strip()
    for entry in list(_open_panels):
        panel = entry.get("panel")
        if panel is None or panel is exclude_panel:
            continue
        try:
            snap = panel.session.state.snapshot()
            peer_band = snap.get("band", "")
            if is_specific_hf_band(peer_band):
                return peer_band.strip()
        except Exception:
            continue
    return raw_band


def _matches_current_band(label, current_band):
    if not current_band:
        return False
    cur = current_band.strip().upper()
    lbl = label.strip().upper()
    if cur == lbl:
        return True
    if "(" in lbl:
        base = lbl.split("(", 1)[0].strip()
        alt = lbl.split("(", 1)[1].rstrip(")").strip()
        if cur == base or cur == alt or cur.startswith(alt):
            return True
    return False


def open_band_selector(parent, title, on_select, current_band="", get_current_band=None):
    """Open a compact subpanel with all 21 predefined HF/VHF/UHF/uW bands."""
    existing = getattr(parent, "_band_selector_win", None)
    if existing is not None:
        try:
            if existing.winfo_exists():
                existing.lift()
                existing.focus_force()
                return existing
        except tk.TclError:
            pass

    win = tk.Toplevel(parent)
    win.title(title)
    win.resizable(False, False)
    win.transient(parent)
    parent._band_selector_win = win

    buttons = []
    last_band = [None]
    after_id = [None]

    def _apply_highlight(band_name):
        for btn, b_label in buttons:
            active = _matches_current_band(b_label, band_name)
            btn.config(bg="light green" if active else "SystemButtonFace")

    def _pick(cmd_code, label):
        on_select(cmd_code, label)
        for btn, b_label in buttons:
            active = b_label == label
            btn.config(bg="light green" if active else "SystemButtonFace")

    hf_frame = tk.LabelFrame(win, text="HF Bands", font=("Helvetica", 9, "bold"), padx=6, pady=4)
    hf_frame.pack(fill=tk.X, padx=8, pady=(6, 4))
    for idx, (label, cmd_code) in enumerate(PREDEFINED_BANDS_HF):
        active = _matches_current_band(label, current_band)
        btn = tk.Button(
            hf_frame,
            text=label,
            width=7,
            font=("Helvetica", 9, "bold"),
            bg="light green" if active else "SystemButtonFace",
            command=lambda c=cmd_code, l=label: _pick(c, l),
        )
        btn.grid(row=idx // 6, column=idx % 6, padx=2, pady=2)
        buttons.append((btn, label))

    vhf_frame = tk.LabelFrame(win, text="VHF / UHF / Microwave Bands", font=("Helvetica", 9, "bold"), padx=6, pady=4)
    vhf_frame.pack(fill=tk.X, padx=8, pady=4)
    for idx, (label, cmd_code) in enumerate(PREDEFINED_BANDS_VHF_UHF):
        active = _matches_current_band(label, current_band)
        btn = tk.Button(
            vhf_frame,
            text=label,
            width=11,
            font=("Helvetica", 9, "bold"),
            bg="light green" if active else "SystemButtonFace",
            command=lambda c=cmd_code, l=label: _pick(c, l),
        )
        btn.grid(row=idx // 5, column=idx % 5, padx=2, pady=2)
        buttons.append((btn, label))

    footer = tk.Frame(win)
    footer.pack(fill=tk.X, padx=8, pady=(2, 6))
    tk.Button(footer, text="Close", width=10, command=win.destroy).pack(side=tk.RIGHT)
    win.bind("<Escape>", lambda _e: win.destroy())

    if callable(get_current_band):
        last_band[0] = current_band

        def _sync_band():
            after_id[0] = None
            try:
                if not win.winfo_exists():
                    return
                live_band = get_current_band() or ""
                if live_band != last_band[0]:
                    last_band[0] = live_band
                    _apply_highlight(live_band)
                after_id[0] = win.after(150, _sync_band)
            except tk.TclError:
                pass

        def _cancel_sync(event):
            if event.widget is win and after_id[0] is not None:
                try:
                    win.after_cancel(after_id[0])
                except tk.TclError:
                    pass
                after_id[0] = None

        win.bind("<Destroy>", _cancel_sync, add="+")
        after_id[0] = win.after(150, _sync_band)

    win.update_idletasks()
    try:
        px = parent.winfo_rootx()
        py = parent.winfo_rooty() + parent.winfo_height() + 4
        win.geometry(f"+{px}+{py}")
    except tk.TclError:
        pass
    return win


def _enable_window_drag(window, handle, set_cursor=False):
    drag_offset = [0, 0]

    def start_drag(event):
        drag_offset[:] = [event.x_root - window.winfo_x(), event.y_root - window.winfo_y()]

    def drag(event):
        x = event.x_root - drag_offset[0]
        y = event.y_root - drag_offset[1]
        window.geometry("+{}+{}".format(x, y))

    if set_cursor:
        handle.configure(cursor="fleur")
    handle.bind("<ButtonPress-1>", start_drag, add="+")
    handle.bind("<B1-Motion>", drag, add="+")


class MeterPanelFrame(tk.Frame):
    """Self-contained meter monitor matching the main pyRFPowerMeter bar.

    Can be mounted inside a floating tk.Toplevel OR docked inside the main window.
    All feature, backup, restore, and migration operations bind strictly to this
    panel's profile host and port so multi-meter setups never cross-target devices.
    """

    def __init__(self, master, profile, on_close=None, start_session=True):
        super().__init__(master, width=PANEL_WIDTH, height=PANEL_HEIGHT)
        self.pack_propagate(False)
        self.profile = station_profiles.normalize_profile(profile)
        self.host = self.profile["meter_ip"]
        self.port = self.profile["meter_port"]
        self._on_close = on_close
        self._after_id = None
        self._closing = False

        self.session = meter_session.MeterSession(
            host=self.host,
            port=self.port,
            meter_id=self.profile["meter_id"],
            profile_name=self.profile["profile_name"],
            hide_power_info=self.profile["hide_power_info"],
        )

        self._build_ui()
        if start_session:
            self.session.start()
            self._schedule_refresh()

    def _build_ui(self):
        self.btn_font = ("Helvetica", 10, "bold")
        self.val_font = ("Helvetica", 12, "bold")
        self.dbm_font = ("Helvetica", 9, "bold")

        # ---- Row 1 (y=0, height=20): Link/RX-TX badge, Web/Cfg, Bands..., Sensors ----
        self.status_lbl = tk.Label(
            self, text="WAIT", font=self.btn_font, fg="grey35", bg="light grey",
            relief=tk.SUNKEN, borderwidth=1,
        )
        self.status_lbl.place(x=6, y=0, bordermode=tk.OUTSIDE, height=20, width=42)

        self.feat_btn = tk.Button(
            self, text="Web/Cfg", font=("Helvetica", 9, "bold"),
            command=self.open_features, padx=1,
        )
        self.feat_btn.place(x=50, y=0, bordermode=tk.OUTSIDE, height=20, width=68)

        self.bands_btn = tk.Button(
            self, text="Bands...", font=("Helvetica", 9, "bold"),
            command=self.open_bands, padx=2,
        )
        self.bands_btn.place(x=120, y=0, bordermode=tk.OUTSIDE, height=20, width=60)

        # Voltage, Current and Temp (exact main-bar styling & compact coordinates)
        tk.Label(self, text=" HV:", font=self.btn_font).place(
            x=314, y=0, bordermode=tk.OUTSIDE, height=20, width=28)
        self.hv_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.hv_a.place(x=342, y=0, bordermode=tk.OUTSIDE, height=20, width=36)

        tk.Label(self, text="12V:", font=self.btn_font).place(
            x=384, y=0, bordermode=tk.OUTSIDE, height=20, width=32)
        self.v14_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.v14_a.place(x=416, y=0, bordermode=tk.OUTSIDE, height=20, width=36)

        tk.Label(self, text="Amps:", font=self.btn_font).place(
            x=458, y=0, bordermode=tk.OUTSIDE, height=20, width=42)
        self.curr_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.curr_a.place(x=500, y=0, bordermode=tk.OUTSIDE, height=20, width=36)

        tk.Label(self, text="T:", font=self.btn_font).place(
            x=542, y=0, bordermode=tk.OUTSIDE, height=20, width=18)
        self.temperature_a = tk.Label(self, text="     ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.temperature_a.place(x=560, y=0, bordermode=tk.OUTSIDE, height=20, width=56)

        # ---- Row 2 (y=22, height=20): Radio/ID, Band, FWD, REF, SWR ----
        self.meter_id_l = tk.Label(
            self, text="Radio:", font=self.btn_font, pady=0, anchor="w", relief=tk.FLAT, borderwidth=1,
        )
        self.meter_id_l.place(x=6, y=22, bordermode=tk.OUTSIDE, height=20, width=44)

        id_text = (
            self.profile["profile_name"][:station_profiles.MAX_PROFILE_NAME_LEN]
            if self.profile.get("profile_name") else self.profile["meter_id"]
        )
        self.meter_id_f = tk.Label(
            self, text=id_text, font=self.btn_font, pady=0, anchor="w", relief=tk.FLAT, borderwidth=1,
        )
        self.meter_id_f.place(x=50, y=22, bordermode=tk.OUTSIDE, height=20, width=64)

        tk.Label(self, text="Band:", font=self.btn_font, padx=2, pady=0, anchor="w").place(
            x=116, y=22, bordermode=tk.OUTSIDE, height=20, width=40)
        self.band_f = tk.Label(
            self, text="     --", font=self.btn_font, padx=4, pady=1, anchor="e", fg="cyan", bg="black",
        )
        self.band_f.place(x=156, y=22, bordermode=tk.OUTSIDE, height=20, width=62)

        tk.Label(self, text="FWD:", font=self.btn_font, anchor="w", pady=0).place(
            x=222, y=22, bordermode=tk.OUTSIDE, height=20, width=38)
        self.f_watts_a = tk.Label(self, text="   NA  ", font=self.val_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.f_watts_a.place(x=260, y=22, bordermode=tk.OUTSIDE, height=20, width=54)
        self.f_dbm_f = tk.Label(self, text="( 0.0dBm)", font=self.dbm_font, fg="cyan", bg="black", anchor="e", pady=2)
        self.f_dbm_f.place(x=314, y=22, bordermode=tk.OUTSIDE, height=20, width=72)

        tk.Label(self, text="REF:", font=self.btn_font, anchor="w", pady=0).place(
            x=390, y=22, bordermode=tk.OUTSIDE, height=20, width=36)
        self.r_watts_a = tk.Label(self, text="  NA  ", font=self.val_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.r_watts_a.place(x=426, y=22, bordermode=tk.OUTSIDE, height=20, width=50)
        self.r_dbm_f = tk.Label(self, text="( 0.0dBm)", font=self.dbm_font, fg="cyan", bg="black", anchor="e", pady=2)
        self.r_dbm_f.place(x=476, y=22, bordermode=tk.OUTSIDE, height=20, width=72)

        tk.Label(self, text="SWR:", font=self.btn_font, pady=0, anchor="w").place(
            x=548, y=22, bordermode=tk.OUTSIDE, height=20, width=38)
        self.swr_a = tk.Label(self, text="NA  ", font=self.val_font, bg="grey94", fg="black", pady=0, anchor="e")
        self.swr_a.place(x=586, y=22, bordermode=tk.OUTSIDE, height=20, width=34)

    def _parent_window(self):
        return self.winfo_toplevel()

    def open_bands(self):
        snap = self.session.state.snapshot()
        open_band_selector(
            self._parent_window(),
            f"Select Band — {self.profile['profile_name']} (ID {self.profile['meter_id']})",
            on_select=lambda code, _lbl: self.session.send_command(code, ""),
            current_band=resolve_hf_display_band(snap["band"], exclude_panel=self),
            get_current_band=lambda: resolve_hf_display_band(
                self.session.state.snapshot()["band"], exclude_panel=self
            ),
        )

    def open_features(self):
        device_features.open_meter_features_dialog(self._parent_window(), self.host, self.port)

    def backup_config(self):
        meter_backup_gui.backup_meter_file(self._parent_window(), self.host, self.port)

    def inspect_backups(self):
        meter_backup_gui.inspect_meter_file_backup(self._parent_window())

    def restore_config(self):
        meter_backup_gui.restore_meter_file(self._parent_window(), self.host, self.port)

    def rollback_history(self):
        meter_backup_gui.rollback_meter_file(self._parent_window(), self.host, self.port)

    def recover_config(self):
        meter_backup_gui.manual_recovery_meter(self._parent_window(), self.host, self.port)

    def backup_legacy_eeprom(self):
        meter_backup_gui.backup_meter(self._parent_window(), self.host, self.port)

    def migrate_eeprom(self):
        meter_backup_gui.migrate_meter_file(self._parent_window(), self.host, self.port)

    def _schedule_refresh(self):
        if self._closing or not self.winfo_exists():
            return
        self._after_id = self.after(50, self._refresh)

    def _refresh(self):
        self._after_id = None
        if self._closing or not self.winfo_exists():
            return
        snap = self.session.state.snapshot()
        hide_pwr = int(self.profile.get("hide_power_info", 0))
        live = snap["connected"] and (time.monotonic() - self.session.state.last_rx_time < 12.0)

        if snap["tx_active"]:
            self.status_lbl.config(text="TX", bg="red", fg="white")
        elif live:
            self.status_lbl.config(text="RX", bg="green", fg="white")
        else:
            self.status_lbl.config(text="WAIT", bg="light grey", fg="grey35")

        curr_band = snap["band"]
        display_band = resolve_hf_display_band(curr_band, exclude_panel=self)
        if not display_band:
            self.band_f.config(text="     --", fg="cyan", bg="black")
        else:
            self.band_f.config(text="%7s" % display_band, fg="yellow", bg="black")

        if curr_band and curr_band != "HF":
            fwd_w = snap["fwd_w"]
            ref_w = snap["ref_w"]
            fwd_dbm = snap["fwd_dbm"]
            ref_dbm = snap["ref_dbm"]

            if hide_pwr != 0:
                self.r_watts_a.config(text="  NA  ")
            else:
                self.r_watts_a.config(text="{0:5.1f}W".format(ref_w))

            if hide_pwr < 2:
                if fwd_w < 1.0:
                    fwd_w = 0.0
                    fwd_dbm = 0.0
                    ref_dbm = 0.0
                    self.f_watts_a.config(text="{0:4.1f}W".format(fwd_w))
                elif fwd_w > 9999:
                    self.f_watts_a.config(text="*OVER*")
                elif fwd_w > 99.9:
                    self.f_watts_a.config(text="{0:4.0f}W".format(fwd_w))
                else:
                    self.f_watts_a.config(text="{0:4.1f}W".format(fwd_w))
            else:
                self.f_watts_a.config(text="   NA  ")

            if hide_pwr >= 2:
                self.f_dbm_f.config(text="(     dBm)")
                self.r_dbm_f.config(text="(     dBm)")
            else:
                self.f_dbm_f.config(text="({0:5.1f}dBm)".format(fwd_dbm))
                self.r_dbm_f.config(text="({0:5.1f}dBm)".format(ref_dbm))
        else:
            self.f_watts_a.config(text="   NA  ")
            self.f_dbm_f.config(text="(     dBm)")
            self.r_watts_a.config(text="  NA  ")
            self.r_dbm_f.config(text="(     dBm)")

        if live or snap["connected"]:
            self.hv_a.config(text="{0:4.1f}".format(snap["hv"]))
            self.v14_a.config(text="{0:4.1f}".format(snap["v14"]))
            self.curr_a.config(text="{0:4.1f}".format(snap["curr"]))
            self.temperature_a.config(text="{0:4.1f}F".format(snap["temp"]))
        else:
            self.hv_a.config(text="  --")
            self.v14_a.config(text="  --")
            self.curr_a.config(text="  --")
            self.temperature_a.config(text="   --F")

        swr = snap["swr"]
        if swr == 0.0 or hide_pwr != 0:
            self.swr_a.config(text="NA  ", bg="grey94", fg="black")
        elif swr > 9.9:
            self.swr_a.config(text="OVR", bg="red", fg="black")
        elif swr > 3.0:
            self.swr_a.config(text="{0:4.1f}".format(swr), bg="red", fg="black")
        else:
            self.swr_a.config(text="{0:4.1f}".format(swr), bg="light green", fg="black")

        self._schedule_refresh()

    def close(self):
        if self._closing:
            return
        self._closing = True
        if self._after_id is not None:
            try:
                self.after_cancel(self._after_id)
            except tk.TclError:
                pass
            self._after_id = None
        self.session.stop(timeout=0.5)
        if callable(self._on_close):
            self._on_close(self)
        try:
            if self.winfo_exists():
                self.destroy()
        except tk.TclError:
            pass


def _profile_ref_for_save(app_dir, profile_path, prof):
    if profile_path:
        try:
            prof_dir = os.path.abspath(station_profiles.profiles_dir(app_dir))
            abs_path = os.path.abspath(profile_path)
            if os.path.dirname(abs_path) == prof_dir:
                return os.path.basename(abs_path)
            return abs_path
        except OSError:
            return str(profile_path)
    return station_profiles.slugify_name(prof.get("profile_name", ""))


def _prune_closed_panels():
    alive = []
    for entry in _open_panels:
        win = entry["window"]
        try:
            if win.winfo_exists():
                alive.append(entry)
        except tk.TclError:
            pass
    _open_panels[:] = alive


def save_open_panels(app_dir):
    """Persist the list of currently open floating meter panels for reopen on next launch."""
    _prune_closed_panels()
    refs = []
    for entry in _open_panels:
        ref = entry.get("profile_ref")
        if ref and ref not in refs:
            refs.append(ref)
    path = os.path.join(app_dir, OPEN_PANELS_FILE)
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"open_panels": refs}, f, indent=2)
    except OSError as error:
        print(f"Could not save open meter panels {path}: {error}")
    return refs


def close_all_panels(app_dir):
    """Save open panels list, then cleanly close every open floating meter panel."""
    save_open_panels(app_dir)
    for entry in list(_open_panels):
        try:
            entry["panel"].close()
        except Exception:
            pass
    _open_panels.clear()


def reopen_saved_panels(parent, app_dir):
    """Reopen any floating meter panels that were open at the previous shutdown."""
    path = os.path.join(app_dir, OPEN_PANELS_FILE)
    try:
        with open(path, "r", encoding="utf-8") as f:
            raw = json.load(f)
    except (FileNotFoundError, OSError, ValueError):
        return []
    refs = raw.get("open_panels") if isinstance(raw, dict) else None
    if not isinstance(refs, list):
        return []
    opened = []
    for ref in refs:
        if not isinstance(ref, str) or not ref.strip():
            continue
        try:
            resolved = station_profiles.resolve_profile_path(ref.strip(), app_dir)
            prof = station_profiles.load_profile(resolved)
            opened.append(open_meter_panel(parent, app_dir, prof, resolved))
        except (OSError, ValueError) as error:
            print(f"Skipping saved meter panel '{ref}': {error}")
    return opened


def open_meter_panel(parent, app_dir, profile, profile_path=None):
    prof = station_profiles.normalize_profile(profile)
    panel_key = f"{prof['profile_name']}|{prof['meter_ip']}:{prof['meter_port']}"
    _prune_closed_panels()
    for entry in _open_panels:
        if entry["key"] == panel_key:
            try:
                entry["window"].lift()
                entry["window"].focus_force()
                return entry["window"], entry["panel"].session
            except tk.TclError:
                pass

    window = tk.Toplevel(parent)
    window.title(
        f"K7MDL Remote Power Meter - {prof['profile_name']} - UDP - Meter ID={prof['meter_id']} ({prof['meter_ip']})"
    )
    window.resizable(False, False)

    entry = {"window": window, "panel": None, "key": panel_key,
             "profile_ref": _profile_ref_for_save(app_dir, profile_path, prof)}

    def _destroy_window(_panel=None):
        if entry in _open_panels:
            _open_panels.remove(entry)
        try:
            if window.winfo_exists():
                window.destroy()
        except tk.TclError:
            pass

    panel = MeterPanelFrame(window, prof, on_close=_destroy_window, start_session=True)
    entry["panel"] = panel
    _open_panels.append(entry)
    panel.pack(fill=tk.BOTH, expand=True)

    # Matching top menu bar (File / Configuration) bound strictly to this panel's meter
    menu = tk.Menu(window)
    window.config(menu=menu)
    filemenu = tk.Menu(menu, tearoff=0)
    menu.add_cascade(label="File", menu=filemenu)
    filemenu.add_command(label="Close", command=panel.close)

    configmenu = tk.Menu(menu, tearoff=0)
    menu.add_cascade(label="Configuration", menu=configmenu)
    configmenu.add_command(label="Meter Network, Web & Features...", command=panel.open_features)
    configmenu.add_separator()

    backup_menu = tk.Menu(configmenu, tearoff=0)
    configmenu.add_cascade(label="Meter Backup & Restore", menu=backup_menu)
    backup_menu.add_command(label="Backup Configuration...", command=panel.backup_config)
    backup_menu.add_command(label="Inspect / Compare Backups...", command=panel.inspect_backups)
    backup_menu.add_command(label="Restore Configuration...", command=panel.restore_config)
    backup_menu.add_command(label="Rollback History (1-5)...", command=panel.rollback_history)
    backup_menu.add_command(label="Recover Configuration...", command=panel.recover_config)

    legacy_menu = tk.Menu(configmenu, tearoff=0)
    configmenu.add_cascade(label="Legacy Upgrade & Migration (Pre-3.1)", menu=legacy_menu)
    legacy_menu.add_command(label="Backup Legacy EEPROM (v3.0)...", command=panel.backup_legacy_eeprom)
    legacy_menu.add_command(label="Migrate EEPROM to v3.1 File...", command=panel.migrate_eeprom)

    # Enable drag-to-move from any label or panel background (and honor profile hide_titlebar)
    hide_tb = bool(prof.get("hide_titlebar", False))
    if hide_tb:
        window.overrideredirect(True)
    drag_targets = [panel] + [w for w in panel.winfo_children() if isinstance(w, tk.Label)]
    for widget in drag_targets:
        _enable_window_drag(window, widget, set_cursor=hide_tb)

    pos_name = f"pyRFPowerMeter_panel_{station_profiles.slugify_name(prof['profile_name'])}.json"
    window_position.track_auxiliary_window(window, pos_name, on_close=panel.close)
    window.protocol("WM_DELETE_WINDOW", panel.close)
    return window, panel.session


def _prompt_profile(parent, app_dir, title):
    station_profiles.ensure_sample_profiles(app_dir)
    paths = station_profiles.list_profiles(app_dir)
    if not paths:
        messagebox.showinfo(title, "No saved station profiles found.", parent=parent)
        return None, None

    entries = []
    for p in paths:
        try:
            prof = station_profiles.load_profile(p)
            entries.append((p, prof))
        except (OSError, ValueError):
            continue
    if not entries:
        messagebox.showinfo(title, "No valid station profiles found.", parent=parent)
        return None, None

    result = [None, None]
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.transient(parent)
    dlg.grab_set()
    dlg.resizable(False, False)

    tk.Label(dlg, text="Select a station profile to open:", font=("Helvetica", 10, "bold"),
             anchor=tk.W).pack(fill=tk.X, padx=12, pady=(10, 4))

    lb = tk.Listbox(dlg, width=48, height=min(8, max(4, len(entries))), font=("Helvetica", 10))
    for _p, prof in entries:
        lb.insert(tk.END, f"{prof['profile_name']}  (ID {prof['meter_id']} @ {prof['meter_ip']}:{prof['meter_port']})")
    lb.selection_set(0)
    lb.pack(fill=tk.BOTH, expand=True, padx=12, pady=4)

    def _accept(_event=None):
        sel = lb.curselection()
        if not sel:
            return
        idx = sel[0]
        result[0] = entries[idx][1]
        result[1] = entries[idx][0]
        dlg.destroy()

    lb.bind("<Double-Button-1>", _accept)
    dlg.bind("<Return>", _accept)
    dlg.bind("<Escape>", lambda _e: dlg.destroy())

    btns = tk.Frame(dlg)
    btns.pack(fill=tk.X, padx=12, pady=(4, 10))
    tk.Button(btns, text="Open", width=10, command=_accept, font=("Helvetica", 9, "bold")).pack(side=tk.RIGHT, padx=(6, 0))
    tk.Button(btns, text="Cancel", width=10, command=dlg.destroy).pack(side=tk.RIGHT)

    dlg.update_idletasks()
    dlg.wait_window()
    return result[0], result[1]


def choose_and_open_meter_panel(parent, app_dir):
    prof, path = _prompt_profile(parent, app_dir, "Open Additional Meter Panel")
    if prof is None:
        return None
    return open_meter_panel(parent, app_dir, prof, path)
