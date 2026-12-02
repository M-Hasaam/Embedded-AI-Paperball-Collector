"""A whole dashboard in simulation mode for the tests: its files in a temporary folder, a clock the test moves, and a step() that
runs the dashboard's own screen tick."""
import sys
import tempfile
import time
import tkinter as tk
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import dashboard  # noqa: E402

ROOT = None
PUMP = dashboard.Dashboard._pump


def tk_root():
    global ROOT
    if ROOT is None:
        try:
            ROOT = tk.Tk()
        except tk.TclError as e:
            raise unittest.SkipTest(f"no display for Tk: {e}")
        ROOT.withdraw()
    return ROOT


def tearDownModule():
    """A test module that uses these imports this: a Tk left open would catch the styles later tests' windows set."""
    global ROOT
    if ROOT is not None:
        ROOT.destroy()
        ROOT = None


class DashboardTest(unittest.TestCase):
    """build() makes self.app; self.now is the dashboard's clock."""

    def build(self, *flags, prepare=None, default_area=False, **patched):
        """prepare(files): called before the dashboard starts, to put something in its folder. The work area is switched off,
        for tests that put balls wherever they like, unless `default_area` leaves it as a new dashboard has it."""
        root = tk_root()
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.now = 1000.0
        files = {name: self.folder / f"{name.lower()}.json"
                 for name in ("CAR_ADDRESS_FILE", "SERVO_MEMORY_FILE", "SPOT_FILE", "CALIB_FILE", "DIMS_FILE")}
        patches = [mock.patch.object(dashboard, name, value) for name, value in {**files, **patched}.items()]
        patches += [mock.patch.object(dashboard, "data_file", lambda name: self.folder / name),
                    mock.patch.object(dashboard, "calibration_file", lambda name: self.folder / name),
                    mock.patch.object(dashboard, "constants_file", lambda name: self.folder / ("shipped_" + name)),     # (no shipped goal)
                    mock.patch.object(dashboard.Dashboard, "_pump", lambda app: None),
                    mock.patch.object(sys, "argv", ["dashboard.py", *flags]),
                    mock.patch("time.monotonic", lambda: self.now)]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        if not default_area:
            (self.folder / "work_area.json").write_text('{"on": false, "length": 600, "width": 400}', encoding="utf-8")
        if prepare is not None:
            prepare(files)
        self.win = tk.Toplevel(root)
        self.addCleanup(self.destroy)
        self.app = dashboard.Dashboard(self.win)
        self.win.geometry("1400x900+3000+3000")         # off the screen, but laid out
        self.win.update()
        return self.app

    def destroy(self):
        app, root = getattr(self, "app", None), tk_root()
        if app is not None:
            app.closing = True
            app.mpu_log.close()
        root.update()                                   # let what is already queued run while the windows still exist
        for job in root.tk.splitlist(root.tk.call("after", "info")):
            root.tk.call("after", "cancel", job)
        for child in root.winfo_children():
            child.destroy()
        root.update()

    def step(self, seconds, dt=0.05):
        for _ in range(int(round(seconds / dt))):
            self.now += dt
            PUMP(self.app)

    def step_until(self, done, seconds, dt=0.05, watch=None):
        """Run until done() or the time is up; True when done."""
        for _ in range(int(round(seconds / dt))):
            self.now += dt
            PUMP(self.app)
            if watch is not None:
                watch()
            if done():
                return True
        return False

    def real_wait(self, seconds):
        """Let Tk run what was scheduled with after()."""
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            self.win.update()
            time.sleep(0.01)

    def header_buttons(self):
        return [w.cget("text") for w in self.app.header.winfo_children() if isinstance(w, tk.Button)]
