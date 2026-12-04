"""Shared window-position persistence for the desktop app."""

import json
import os
import sys
from tkinter import messagebox


APP_DIR = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
WINDOW_POSITION_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_window.json")


def read_window_position(root, path=None):
    if path is None:
        path = WINDOW_POSITION_FILE
    try:
        with open(path, "r", encoding="utf-8") as f:
            position = json.load(f)
        if (not isinstance(position, dict) or type(position.get("x")) is not int or
                type(position.get("y")) is not int):
            raise ValueError("window position must contain integer x and y coordinates")
        x, y = position["x"], position["y"]
        left, top = root.winfo_vrootx(), root.winfo_vrooty()
        if not (left <= x < left + root.winfo_vrootwidth() and
                top <= y < top + root.winfo_vrootheight()):
            print("Saved window position is outside the virtual desktop; using the default.")
            return None
        return x, y
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as e:
        print("Could not read window position {}: {}".format(path, e))
        return None


def remember_window_position(root, event, last_position):
    if event.widget is root and root.state() == "normal":
        last_position[:] = [root.winfo_x(), root.winfo_y()]


def _write_position(position, path, parent):
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"x": position[0], "y": position[1]}, f, indent=2)
        return True
    except OSError as e:
        print("Could not save window position {}: {}".format(path, e))
        if parent is not None and parent.winfo_exists():
            messagebox.showwarning("Window position", "Could not save the window position:\n{}".format(e),
                                   parent=parent)
        return False


def save_window_position(root, last_position, path=None):
    if path is None:
        path = WINDOW_POSITION_FILE
    position = (root.winfo_x(), root.winfo_y()) if root.state() == "normal" else last_position
    return _write_position(position, path, root)


def track_auxiliary_window(window, filename, on_close=None, allow_close=True):
    path = os.path.join(APP_DIR, filename)
    position = read_window_position(window, path)
    if position is not None:
        window.geometry("+{}+{}".format(*position))
    window.update_idletasks()
    last_position = [window.winfo_x(), window.winfo_y()]
    saved = [False]
    window.bind("<Configure>", lambda event: remember_window_position(window, event, last_position), add="+")

    def destroyed(event):
        if event.widget is window and not saved[0]:
            _write_position(last_position, path, window.master)

    def close():
        save_window_position(window, last_position, path)
        saved[0] = True
        if on_close is not None:
            on_close()
        window.destroy()

    window.bind("<Destroy>", destroyed, add="+")
    window.protocol("WM_DELETE_WINDOW", close if allow_close else lambda: None)
