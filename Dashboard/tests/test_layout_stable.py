import sys
import threading
import tkinter as tk
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import dashboard  # noqa: E402

ROOT = None


def setUpModule():
    global ROOT
    try:
        ROOT = tk.Tk()
    except tk.TclError as e:
        raise unittest.SkipTest(f"no display for Tk: {e}")


def tearDownModule():
    if ROOT is not None:
        ROOT.destroy()


class FakeCamera:
    def __init__(self, *args):
        self.lock = threading.Lock()
        self.last_jpeg, self.connected, self.link_kbps = b"", False, 0.0
        self.stop_event = threading.Event()
        self.rotate = None

    def start(self):
        pass

    def snapshot(self):
        return 0, None


class FakeDetector:
    def __init__(self, camera):
        self.enabled, self.conf, self.error = False, 0.5, ""
        self.stop_event = threading.Event()

    def start(self):
        pass

    def latest(self):
        return None

    def latest_frame(self):
        return None


class LayoutStableTest(unittest.TestCase):
    """The columns must keep their size while the numbers and messages inside the cards change: the whole window used to jump
    sideways (and look like it flickered) whenever a text got longer or shorter."""

    def setUp(self):
        patches = [mock.patch.object(dashboard, "CameraWorker", FakeCamera), mock.patch.object(dashboard, "DetectorWorker", FakeDetector),
                   mock.patch.object(dashboard.Dashboard, "_pump", lambda self: None), mock.patch.object(sys, "argv", ["dashboard.py", "--no-ble"])]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.win = tk.Toplevel(ROOT)
        self.app = dashboard.Dashboard(self.win)
        self.win.geometry("1400x900+3000+3000")
        self.addCleanup(self.win.destroy)
        self.win.update()

    def sizes(self):
        self.win.update()
        return (self.win.grid_bbox(0, 1)[2:], self.win.grid_bbox(1, 1)[2:], self.win.grid_bbox(0, 2)[3], self.app.dist_bar.winfo_width())

    def test_the_columns_do_not_move_when_the_texts_change(self):
        app = self.app
        before = self.sizes()
        app.enc_speed_var.set("132.0 cm/s")
        app.run_status_var.set("Turn -5.90978 deg: done (turn error -0.6 deg), then driving 60 cm straight ahead")
        app.cam_info.configure(text="640×480  ·  1234 KB/frame  ·  link 1957 KB/s")
        app.detect_status_var.set("yolo_20261108_152427.jpg: 2 paper balls, best 87%, 31 ms")
        app.car_text.set("Connected to AI_Car_with_a_very_long_name (3.5 s)")
        app.tof_var.set("Gripper 1200 mm · in jaws · no readings")
        self.assertEqual(self.sizes(), before)


    def header_buttons(self):
        """{label: widget} of the window buttons in the top bar."""
        wanted = ("Drive", "Collect", "Moves", "Pulse chart", "Path map", "STOP")
        return {w.cget("text"): w for w in self.app.header.winfo_children() if "text" in w.keys() and w.cget("text") in wanted}

    def test_the_window_buttons_stay_put_while_the_connection_messages_change(self):
        app = self.app
        buttons = self.header_buttons()
        self.assertEqual(len(buttons), 6)
        places = []
        for camera, car in (("x", "x"), ("Connecting to 192.168.4.1:8080 ...", "Connected to AI_Car (2.5 s)"),
                            ("Connected", "Looking for AI_Car over Bluetooth (attempt 12) ...")):
            app.cam_text.set(camera)
            app.car_text.set(car)
            self.win.update()
            places.append({name: b.winfo_x() for name, b in buttons.items()})
        self.assertEqual(places[0], places[1])
        self.assertEqual(places[0], places[2])

    def test_the_window_buttons_sit_by_the_title_clear_of_the_messages(self):
        app = self.app
        app.cam_text.set("Connecting to 192.168.4.1:8080 ...")
        for width in (1600, 1100, 900):
            self.win.geometry(f"{width}x900+3000+3000")
            self.win.update()
            buttons = self.header_buttons()
            order = sorted(buttons, key=lambda name: buttons[name].winfo_x())
            self.assertEqual(order, ["Drive", "Collect", "Moves", "Pulse chart", "Path map", "STOP"], width)
            title_end = max(w.winfo_x() + w.winfo_width() for w in app.header.winfo_children()
                            if "text" in w.keys() and w.cget("text").strip() in ("LitterVision", "car dashboard"))
            self.assertTrue(title_end <= buttons["Drive"].winfo_x() <= title_end + 40, f"not next to the title at {width} px")
            last = buttons["STOP"]
            self.assertLessEqual(last.winfo_x() + last.winfo_width(), app.cam_badge.winfo_x(), f"overlap at {width} px")

    def test_the_pose_buttons_and_the_warm_up_stand_in_a_row(self):
        self.win.update()
        row = self.app.idle_note.master
        buttons = [w for w in row.winfo_children() if isinstance(w, tk.Button)]
        self.assertEqual([w.cget("text") for w in buttons], ["All default", "All closed", "All open", "Warm-up"])
        for w in buttons:
            self.assertEqual(w.winfo_width(), w.winfo_reqwidth(), w.cget("text"))          # none is squeezed

    def test_the_warm_up_controls_are_compact(self):
        self.win.update()
        row = self.app.idle_note.master
        parts = [w for w in row.pack_slaves() if w is not self.app.idle_note]
        start = parts.index(self.app.warmup_button)
        width = parts[-1].winfo_x() + parts[-1].winfo_width() - self.app.warmup_button.winfo_x()
        self.assertLessEqual(width, 215, [w.winfo_width() for w in parts[start:]])      # it was about 400 px

    def gripper_buttons(self):
        row = self.app.servo_scales[0].master.winfo_children()[0]           # the gripper's title row
        return row, {w.cget("text"): w for w in row.winfo_children() if isinstance(w, tk.Button)}

    def test_open_and_close_buttons_stand_by_the_gripper_title(self):
        _, buttons = self.gripper_buttons()
        self.assertEqual(sorted(buttons), ["Close", "Open"])

    def test_open_goes_to_the_gripper_sliders_lowest_value_and_close_to_its_highest(self):
        sent = []
        self.app.send_servo_command = lambda index, angle, speed: sent.append((index, angle))
        _, buttons = self.gripper_buttons()
        for lo, hi in ((0, 180), (20, 150)):                                 # the range slider decides the ends
            self.app.servo_scales[0].configure(from_=lo, to=hi)
            sent.clear()
            buttons["Open"].invoke()
            self.assertEqual(int(self.app.servo_scales[0].get()), lo)
            buttons["Close"].invoke()
            self.assertEqual(int(self.app.servo_scales[0].get()), hi)
            self.assertEqual(sent, [(0, lo), (0, hi)])

    def test_they_stop_a_running_warm_up(self):
        self.app.send_servo_command = lambda index, angle, speed: None
        self.app.warmup.active = True
        _, buttons = self.gripper_buttons()
        buttons["Close"].invoke()
        self.assertFalse(self.app.warmup.active)

    def test_the_gripper_title_row_fits_and_costs_no_height(self):
        for width in (1400, 1100):
            self.win.geometry(f"{width}x900+3000+3000")
            self.win.update()
            row, buttons = self.gripper_buttons()
            for w in row.winfo_children():
                self.assertEqual(w.winfo_width(), w.winfo_reqwidth(), f"squeezed at {width} px: {w.cget('text')}")
            elbow = self.app.servo_scales[1].master.winfo_children()[0]
            self.assertEqual(row.winfo_height(), elbow.winfo_height(), width)       # the four sliders stay in line
            self.assertLessEqual(self.win.winfo_reqheight(), 880)

    def test_the_drop_down_boxes_can_be_read(self):
        # a read-only box kept its pale colours: pale text on a pale box in the Collect window
        style = dashboard.ttk.Style(self.win)
        for state in (["readonly"], ["readonly", "focus"]):
            self.assertEqual(str(style.lookup("TCombobox", "fieldbackground", state)), dashboard.CARD_HI, state)
            self.assertEqual(str(style.lookup("TCombobox", "foreground", state)), dashboard.TEXT, state)
        self.assertEqual(str(style.lookup("TCombobox", "selectbackground", ["readonly", "focus"])), dashboard.CARD_HI)
        self.assertEqual(str(style.lookup("TCombobox", "selectforeground", ["readonly", "focus"])), dashboard.TEXT)

    def test_the_gripper_reading_does_not_make_the_window_taller(self):
        # a block of its own for the gripper sensor made the window 91 px taller (957 instead of 866) and cut off the Drive card
        self.win.update_idletasks()
        self.assertLessEqual(self.win.winfo_reqheight(), 880)

    def test_the_gripper_line_never_covers_the_card_title(self):
        # in a narrower window the full text covered the title ("DISTANCE (ULTRASON"): it must get shorter instead
        app = self.app
        app.tof_var.set("Gripper 54 mm · in jaws")
        for width in (1400, 1100, 900, 760):
            self.win.geometry(f"{width}x900+3000+3000")
            self.win.update()
            title = app.tof_title
            self.assertLessEqual(title.winfo_x() + title.winfo_reqwidth(), app.tof_label.winfo_x(), f"covered at {width} px")
            self.assertIn("54", app.tof_shown.get())                      # still says the number

    def test_the_full_text_is_shown_when_there_is_room(self):
        app = self.app
        app.tof_var.set("Gripper 54 mm · in jaws")
        self.win.geometry("1600x900+3000+3000")
        self.win.update()
        self.assertEqual(app.tof_shown.get(), "Gripper 54 mm · in jaws")


if __name__ == "__main__":
    unittest.main()
