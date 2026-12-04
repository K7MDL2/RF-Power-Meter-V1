"""Reusable per-meter panel (docked or floating) with independent Backup & Restore."""

from pathlib import Path
import tkinter as tk
from tkinter import messagebox, simpledialog

import meter_backup_gui
import meter_session
import station_profiles
import window_position


BAND_BUTTONS = (
    ("HF", "230"),
    ("6M", "241"),
    ("2M", "242"),
    ("1.25M", "243"),
    ("70cm", "244"),
    ("33cm", "245"),
    ("23cm", "246"),
)


class MeterPanelFrame(tk.Frame):
    """Self-contained meter monitor, band selector, and backup/restore panel.

    Can be mounted inside a floating tk.Toplevel OR docked inside the main window.
    All backup/restore/migration operations bind strictly to this panel's profile
    host and port so multi-meter setups never cross-target devices.
    """

    def __init__(self, master, profile, on_close=None, start_session=True):
        super().__init__(master, bd=1, relief=tk.GROOVE, padx=6, pady=4)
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
        top = tk.Frame(self)
        top.pack(fill=tk.X)
        tk.Label(
            top,
            text=f"{self.profile['profile_name']}  [ID {self.profile['meter_id']} @ {self.host}:{self.port}]",
            font=("Helvetica", 10, "bold"),
        ).pack(side=tk.LEFT)

        self.band_label = tk.Label(top, text="Band: --", font=("Helvetica", 10, "bold"), fg="navy", padx=10)
        self.band_label.pack(side=tk.LEFT)

        self.tx_label = tk.Label(top, text="RX", font=("Helvetica", 9, "bold"),
                                 bg="green", fg="white", width=4)
        self.tx_label.pack(side=tk.RIGHT, padx=(4, 0))

        self.tools_btn = tk.Menubutton(top, text="Backup / Restore", relief=tk.RAISED, font=("Helvetica", 9))
        tools_menu = tk.Menu(self.tools_btn, tearoff=0)
        self.tools_btn.config(menu=tools_menu)
        tools_menu.add_command(label="Backup Configuration...", command=self.backup_config)
        tools_menu.add_command(label="Inspect / Compare Backups...", command=self.inspect_backups)
        tools_menu.add_command(label="Restore Configuration...", command=self.restore_config)
        tools_menu.add_command(label="Rollback History (1-5)...", command=self.rollback_history)
        tools_menu.add_command(label="Recover Configuration...", command=self.recover_config)
        tools_menu.add_separator()
        tools_menu.add_command(label="Backup Legacy EEPROM (v3.0)...", command=self.backup_legacy_eeprom)
        tools_menu.add_command(label="Migrate EEPROM to v3.1 File...", command=self.migrate_eeprom)
        self.tools_btn.pack(side=tk.RIGHT, padx=4)

        if callable(self._on_close):
            tk.Button(top, text="X", width=2, command=self.close, font=("Helvetica", 8, "bold")).pack(
                side=tk.RIGHT, padx=(2, 0))

        readout = tk.Frame(self, pady=2)
        readout.pack(fill=tk.X)
        self.fwd_var = tk.StringVar(value="Fwd: 0.0 W")
        self.ref_var = tk.StringVar(value="Ref: 0.0 W")
        self.swr_var = tk.StringVar(value="SWR: 0.0")
        self.volts_var = tk.StringVar(value="HV: 0.0V   14V: 0.0V   Curr: 0.0A   Temp: 0.0F")

        if self.profile["hide_power_info"] < 2:
            tk.Label(readout, textvariable=self.fwd_var, font=("Helvetica", 10, "bold"),
                     width=14, anchor=tk.W).pack(side=tk.LEFT)
        if self.profile["hide_power_info"] == 0:
            tk.Label(readout, textvariable=self.ref_var, font=("Helvetica", 10),
                     width=14, anchor=tk.W).pack(side=tk.LEFT)
            self.swr_lbl = tk.Label(readout, textvariable=self.swr_var,
                                    font=("Helvetica", 10, "bold"), width=11, anchor=tk.W)
            self.swr_lbl.pack(side=tk.LEFT)
        else:
            self.swr_lbl = None

        tk.Label(self, textvariable=self.volts_var, font=("Helvetica", 9), fg="gray25",
                 anchor=tk.W).pack(fill=tk.X)

        bands = tk.Frame(self, pady=2)
        bands.pack(fill=tk.X)
        for label, cmd_code in BAND_BUTTONS:
            tk.Button(bands, text=label, width=6,
                      command=lambda code=cmd_code: self.session.send_command(code, "")).pack(
                side=tk.LEFT, padx=2)

    def _parent_window(self):
        return self.winfo_toplevel()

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
        self.band_label.config(text=f"Band: {snap['band'] or '--'}")
        self.tx_label.config(text="TX" if snap["tx_active"] else "RX",
                             bg="red" if snap["tx_active"] else "green")
        self.fwd_var.set(f"Fwd: {snap['fwd_w']:.1f} W")
        self.ref_var.set(f"Ref: {snap['ref_w']:.1f} W")
        self.swr_var.set(f"SWR: {snap['swr']:.1f}")
        if self.swr_lbl is not None:
            self.swr_lbl.config(bg="red" if snap["swr"] > 3.0 else self.cget("bg"),
                                fg="white" if snap["swr"] > 3.0 else "black")
        self.volts_var.set(
            f"HV: {snap['hv']:.1f}V   14V: {snap['v14']:.1f}V   "
            f"Curr: {snap['curr']:.1f}A   Temp: {snap['temp']:.1f}F"
        )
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
    window.title(f"RF Power Meter - {prof['profile_name']} ({prof['meter_ip']})")
    window.resizable(False, False)

    def _destroy_window(_panel=None):
        try:
            if window.winfo_exists():
                window.destroy()
        except tk.TclError:
            pass

    panel = MeterPanelFrame(window, prof, on_close=_destroy_window, start_session=True)
    panel.pack(fill=tk.BOTH, expand=True)

    pos_name = f"pyRFPowerMeter_panel_{station_profiles.slugify_name(prof['profile_name'])}.json"
    window_position.track_auxiliary_window(window, pos_name)
    window.protocol("WM_DELETE_WINDOW", panel.close)
    return window, panel.session


def _prompt_profile(parent, app_dir, title):
    station_profiles.ensure_sample_profiles(app_dir)
    paths = station_profiles.list_profiles(app_dir)
    if not paths:
        messagebox.showinfo(title, "No saved station profiles found.", parent=parent)
        return None, None
    names = [Path(p).stem for p in paths]
    choice = simpledialog.askstring(
        title,
        "Enter profile name:\n\n  " + "\n  ".join(names),
        initialvalue=names[0],
        parent=parent,
    )
    if not choice:
        return None, None
    try:
        path = station_profiles.resolve_profile_path(choice.strip(), app_dir)
        prof = station_profiles.load_profile(path)
    except (OSError, ValueError) as error:
        messagebox.showerror(title, str(error), parent=parent)
        return None, None
    return prof, path


def choose_and_open_meter_panel(parent, app_dir):
    prof, path = _prompt_profile(parent, app_dir, "Open Floating Meter Panel")
    if prof is None:
        return None
    return open_meter_panel(parent, app_dir, prof, path)
