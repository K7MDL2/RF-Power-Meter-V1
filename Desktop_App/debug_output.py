"""Thread-safe debug output and an optional Tk log viewer."""

from collections import deque
import ctypes
import io
import sys
import threading
import tkinter as tk
import tkinter.messagebox
import traceback
from types import TracebackType
from typing import Deque, Optional, TextIO, Tuple, Type
import window_position


class DebugOutput:
    def __init__(self, limit: int = 128 * 1024):
        self.limit = limit
        self._chunks: Deque[str] = deque()
        self._length = 0
        self._revision = 0
        self._lock = threading.Lock()
        self._window: Optional[tk.Toplevel] = None

    def append(self, text: str):
        if not text:
            return
        with self._lock:
            text = text[-self.limit:]
            self._chunks.append(text)
            self._length += len(text)
            while self._length > self.limit:
                excess = self._length - self.limit
                first = self._chunks.popleft()
                if len(first) > excess:
                    self._chunks.appendleft(first[excess:])
                    self._length -= excess
                else:
                    self._length -= len(first)
            self._revision += 1

    def snapshot(self) -> Tuple[int, str]:
        with self._lock:
            return self._revision, "".join(self._chunks)

    def install(self):
        sys.stdout = _DebugStream(sys.stdout, self, "stdout")
        sys.stderr = _DebugStream(sys.stderr, self, "stderr")

    def show(self, parent: tk.Misc):
        if self._window is not None:
            self._window.deiconify()
            self._window.lift()
            return
        window = tk.Toplevel(parent)
        self._window = window
        window.title("RF Wattmeter Debug Log")
        window.geometry("800x400")
        scrollbar = tk.Scrollbar(window)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        horizontal = tk.Scrollbar(window, orient=tk.HORIZONTAL)
        horizontal.pack(side=tk.BOTTOM, fill=tk.X)
        text = tk.Text(window, wrap=tk.NONE, yscrollcommand=scrollbar.set,
                       xscrollcommand=horizontal.set)
        scrollbar.config(command=text.yview)
        horizontal.config(command=text.xview)
        text.pack(fill=tk.BOTH, expand=True)
        text.config(state=tk.DISABLED)
        revision = [-1]
        refresh_id = None

        def refresh():
            nonlocal refresh_id
            current, contents = self.snapshot()
            if current != revision[0]:
                follow = text.yview()[1] >= 0.999
                text.config(state=tk.NORMAL)
                text.delete("1.0", tk.END)
                text.insert("1.0", contents)
                text.config(state=tk.DISABLED)
                if follow:
                    text.see(tk.END)
                revision[0] = current
            refresh_id = window.after(250, refresh)

        def close():
            if refresh_id is not None:
                window.after_cancel(refresh_id)
            self._window = None

        window_position.track_auxiliary_window(window, "pyRFPowerMeter_debug_window.json", on_close=close)
        refresh()


class _DebugStream(io.TextIOBase):
    encoding = "utf-8"

    def __init__(self, original: Optional[TextIO], output: DebugOutput, name: str):
        self.original = original
        self.output = output
        self.name = name
        self.encoding = (original.encoding or "utf-8") if original is not None else "utf-8"

    def writable(self):
        return True

    def isatty(self):
        return self.original.isatty() if self.original is not None else False

    def write(self, text: str):
        self.output.append(text)
        if self.original is not None:
            try:
                self.original.write(text)
            except (OSError, ValueError) as error:
                self.output.append("\n[Original {} unavailable: {}]\n".format(self.name, error))
                self.original = None
        return len(text)

    def flush(self):
        if self.original is not None:
            try:
                self.original.flush()
            except (OSError, ValueError) as error:
                self.output.append("\n[Original {} unavailable: {}]\n".format(self.name, error))
                self.original = None


def hide_owned_windows_console():
    if sys.platform != "win32":
        return False
    kernel32 = ctypes.windll.kernel32
    user32 = ctypes.windll.user32
    kernel32.GetConsoleWindow.restype = ctypes.c_void_p
    window = kernel32.GetConsoleWindow()
    if not window:
        return False
    processes = (ctypes.c_ulong * 2)()
    count = kernel32.GetConsoleProcessList(processes, len(processes))
    if count == 0:
        print("Could not determine console ownership; leaving it visible.", file=sys.stderr)
        return False
    if count == 1:
        user32.ShowWindow(ctypes.c_void_p(window), 0)
        return True
    return False


def report_unhandled_exceptions():
    original_hook = sys.excepthook

    def report(error_type: Type[BaseException], error: BaseException, tb: Optional[TracebackType]):
        original_hook(error_type, error, tb)
        tkinter.messagebox.showerror(
            "RF Wattmeter error",
            "".join(traceback.format_exception(error_type, error, tb)),
        )

    sys.excepthook = report
