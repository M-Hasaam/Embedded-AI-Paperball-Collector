"""The real car's window: Collect is a tab beside Drive, with STOP in the header."""
import sys
import tkinter as tk
import unittest
import unittest.mock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
import test_front_distance as real  # noqa: E402      (the module: its tests are not run again here)


class TabsTest(unittest.TestCase):
    setUpClass = classmethod(real.DashboardFrontTest.__dict__["setUpClass"].__func__)
    tearDownClass = classmethod(real.DashboardFrontTest.__dict__["tearDownClass"].__func__)
    setUp = real.DashboardFrontTest.setUp

    def button(self, text):
        return next(w for w in self.app.header.winfo_children() if isinstance(w, tk.Button) and w.cget("text") == text)

    def test_collect_is_a_tab_beside_drive_with_its_setup_folded_away(self):
        app = self.app
        self.button("Collect").invoke()
        app.root.update()
        window = app.collect_window
        self.assertIsInstance(window.win, tk.Frame)
        self.assertTrue(app.collect_tab.winfo_manager())
        self.assertFalse(app.drive_tab.winfo_manager())
        self.assertFalse(window.setup_frame.winfo_manager())
        window.toggle_setup()
        app.root.update()
        self.assertTrue(window.setup_frame.winfo_manager())
        self.assertFalse(window.collect_button.winfo_ismapped())
        for kept in (window.setup_button, window.log_box):                # nothing pushed off the tab
            self.assertTrue(kept.winfo_ismapped())
            self.assertLessEqual(kept.winfo_rooty() + kept.winfo_height(), app.collect_tab.winfo_rooty() + app.collect_tab.winfo_height())
        window.toggle_setup()
        app.root.update()
        self.assertTrue(window.collect_button.winfo_ismapped())
        self.assertFalse(window.setup_frame.winfo_manager())
        self.button("Drive").invoke()
        app.root.update()
        self.assertTrue(app.drive_tab.winfo_manager())
        self.assertFalse(app.collect_tab.winfo_manager())
        self.assertIs(app.collect_window, window)                  # hidden, not closed
        self.button("STOP").invoke()

    def test_no_part_opens_a_window_of_its_own_and_the_port_stays_free(self):
        app = self.app
        with unittest.mock.patch.object(dashboard, "PulseListener") as listener:
            for label, part, tab in (("Path map", "path_window", app.path_tab), ("Moves", "moves_window", app.moves_tab),
                                     ("Pulse chart", "pulse_window", app.pulse_tab)):
                self.button(label).invoke()
                app.root.update()
                window = getattr(app, part)
                self.assertNotIsInstance(window.win, tk.Toplevel, label)
                self.assertEqual(window.win.master, tab, label)
                self.assertTrue(tab.winfo_manager(), label)
                self.assertEqual(self.button(label).cget("bg"), dashboard.ACCENT)
            self.assertEqual([w for w in app.root.winfo_children() if isinstance(w, tk.Toplevel)], [])
            listener.assert_not_called()                              # opening the tab does not take the port
            app.pulse_window.toggle_reading()
            listener.assert_called_once()
            app.pulse_window.toggle_reading()
            self.assertIsNone(app.pulse_window.listener)
        self.button("Drive").invoke()
        app.root.update()
        self.assertTrue(app.servo_card.winfo_manager())
