"""Reusable per-meter panel (docked or floating) matching the main meter bar look & feel."""

import time
import tkinter as tk
from tkinter import messagebox

import device_features
import meter_backup_gui
import meter_session
import station_profiles
import window_position


PANEL_WIDTH = 708
PANEL_HEIGHT = 44

# Matches main App band buttons (label, cmd_code, x, padx)
BAND_BUTTONS = (
    (" HF ", "230", 135, 2),
    (" 50 ", "241", 171, 2),
    ("144", "242", 208, 5),
    ("222", "243", 245, 5),
    ("432", "244", 282, 5),
    ("902", "245", 319, 5),
    ("1296", "246", 356, 1),
)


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

        # ---- Row 1 (y=0, height=20): Link/RX-TX badge, Features, Band buttons, Sensors ----
        self.status_lbl = tk.Label(
            self, text="WAIT", font=self.btn_font, fg="grey35", bg="light grey",
            relief=tk.SUNKEN, borderwidth=1,
        )
        self.status_lbl.place(x=10, y=0, bordermode=tk.OUTSIDE, height=20, width=42)

        self.feat_btn = tk.Button(
            self, text="Web/Cfg", font=("Helvetica", 9, "bold"),
            command=self.open_features, padx=1,
        )
        self.feat_btn.place(x=54, y=0, bordermode=tk.OUTSIDE, height=20, width=76)

        for label, cmd_code, x_pos, pad_x in BAND_BUTTONS:
            btn = tk.Button(
                self,
                text=label,
                command=lambda code=cmd_code: self.session.send_command(code, ""),
                fg="black",
                font=self.btn_font,
                padx=pad_x,
                state="normal",
            )
            btn.place(x=x_pos, y=0, bordermode=tk.OUTSIDE, height=20, width=36)

        # Voltage, Current and Temp (exact main-bar styling & coordinates)
        tk.Label(self, text=" HV:", font=self.btn_font).place(
            x=404, y=0, bordermode=tk.OUTSIDE, height=20, width=30)
        self.hv_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.hv_a.place(x=434, y=0, bordermode=tk.OUTSIDE, height=20, width=34)

        tk.Label(self, text="12V:", font=self.btn_font).place(
            x=476, y=0, bordermode=tk.OUTSIDE, height=20, width=30)
        self.v14_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.v14_a.place(x=506, y=0, bordermode=tk.OUTSIDE, height=20, width=34)

        tk.Label(self, text="Amps:", font=self.btn_font).place(
            x=549, y=0, bordermode=tk.OUTSIDE, height=20, width=40)
        self.curr_a = tk.Label(self, text="    ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.curr_a.place(x=592, y=0, bordermode=tk.OUTSIDE, height=20, width=34)

        tk.Label(self, text="T:", font=self.btn_font).place(
            x=634, y=0, bordermode=tk.OUTSIDE, height=20, width=17)
        self.temperature_a = tk.Label(self, text="     ", font=self.btn_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.temperature_a.place(x=651, y=0, bordermode=tk.OUTSIDE, height=20, width=48)

        # ---- Row 2 (y=22, height=20): Radio/ID, Band, FWD, REF, SWR ----
        self.meter_id_l = tk.Label(
            self, text="Radio: ", font=self.btn_font, pady=0, anchor="w", relief=tk.FLAT, borderwidth=1,
        )
        self.meter_id_l.place(x=10, y=22, bordermode=tk.OUTSIDE, height=20, width=46)

        id_text = f"{self.profile['profile_name'][:8]}" if self.profile.get("profile_name") else self.profile["meter_id"]
        self.meter_id_f = tk.Label(
            self, text=id_text, font=self.btn_font, pady=0, anchor="w", relief=tk.FLAT, borderwidth=1,
        )
        self.meter_id_f.place(x=54, y=22, bordermode=tk.OUTSIDE, height=20, width=86)

        tk.Label(self, text="Band: ", font=self.btn_font, padx=5, pady=0, anchor="w").place(
            x=140, y=22, bordermode=tk.OUTSIDE, height=20, width=46)
        self.band_f = tk.Label(
            self, text="     --", font=self.btn_font, padx=5, pady=1, anchor="e", fg="cyan", bg="black",
        )
        self.band_f.place(x=186, y=22, bordermode=tk.OUTSIDE, height=20, width=66)

        tk.Label(self, text=" FWD:", font=self.btn_font, anchor="w", pady=0).place(
            x=250, y=22, bordermode=tk.OUTSIDE, height=20, width=44)
        self.f_watts_a = tk.Label(self, text="   NA  ", font=self.val_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.f_watts_a.place(x=294, y=22, bordermode=tk.OUTSIDE, height=20, width=60)
        self.f_dbm_f = tk.Label(self, text="( 0.0dBm)", font=self.dbm_font, fg="cyan", bg="black", anchor="e", pady=2)
        self.f_dbm_f.place(x=354, y=22, bordermode=tk.OUTSIDE, height=20, width=80)

        tk.Label(self, text=" REF:", font=self.btn_font, anchor="w", pady=0).place(
            x=434, y=22, bordermode=tk.OUTSIDE, height=20, width=42)
        self.r_watts_a = tk.Label(self, text="  NA  ", font=self.val_font, fg="yellow", bg="black", anchor="e", pady=0)
        self.r_watts_a.place(x=477, y=22, bordermode=tk.OUTSIDE, height=20, width=60)
        self.r_dbm_f = tk.Label(self, text="( 0.0dBm)", font=self.dbm_font, fg="cyan", bg="black", anchor="e", pady=2)
        self.r_dbm_f.place(x=537, y=22, bordermode=tk.OUTSIDE, height=20, width=80)

        tk.Label(self, text="SWR:", font=self.btn_font, pady=0, anchor="w").place(
            x=626, y=22, bordermode=tk.OUTSIDE, height=20, width=40)
        self.swr_a = tk.Label(self, text="NA  ", font=self.val_font, bg="grey94", fg="black", pady=0, anchor="e")
        self.swr_a.place(x=666, y=22, bordermode=tk.OUTSIDE, height=20, width=40)

    def _parent_window(self):
        return self.winfo_toplevel()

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
            self.meter_id_l.config(bg="red")
        elif live:
            self.status_lbl.config(text="RX", bg="green", fg="white")
            self.meter_id_l.config(bg="grey94")
        else:
            self.status_lbl.config(text="WAIT", bg="light grey", fg="grey35")
            self.meter_id_l.config(bg="grey94")

        curr_band = snap["band"]
        if not curr_band:
            self.band_f.config(text="     --", fg="cyan", bg="black")
        else:
            self.band_f.config(text="%7s" % curr_band, fg="yellow", bg="black")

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


def open_meter_panel(parent, app_dir, profile, profile_path=None):
    prof = station_profiles.normalize_profile(profile)
    window = tk.Toplevel(parent)
    window.title(
        f"K7MDL Remote Power Meter - {prof['profile_name']} - UDP - Meter ID={prof['meter_id']} ({prof['meter_ip']})"
    )
    window.resizable(False, False)

    def _destroy_window(_panel=None):
        try:
            if window.winfo_exists():
                window.destroy()
        except tk.TclError:
            pass

    panel = MeterPanelFrame(window, prof, on_close=_destroy_window, start_session=True)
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
