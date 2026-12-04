"""Start the desktop app without creating a Windows command window."""

from pathlib import Path
import runpy
import traceback
import tkinter.messagebox

try:
    runpy.run_path(str(Path(__file__).with_suffix(".py")), run_name="__main__")
except Exception as error:
    tkinter.messagebox.showerror("RF Wattmeter startup error", traceback.format_exc())
    raise SystemExit(1) from error
