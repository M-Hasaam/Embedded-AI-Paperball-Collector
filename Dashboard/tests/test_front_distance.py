import sys
import threading
import time
import tkinter as tk
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.front_distance import GRIPPER_AHEAD_CM, front_distance  # noqa: E402
from test_layout_stable import FakeCamera, FakeDetector  # noqa: E402

DOWN, UP = 150, 90          # shoulder angles: arm reached down, arm raised


def front(shoulder=DOWN, ultrasonic=2.4, tof_mm=93, fresh=True):
    return front_distance(shoulder, ultrasonic, tof_mm, fresh, near_mm=80)


class FrontDistanceTest(unittest.TestCase):
    def test_the_gripper_sensor_sits_8_cm_ahead_of_the_ultrasonic(self):
        self.assertEqual(GRIPPER_AHEAD_CM, 8.0)

    def test_with_the_arm_down_it_is_the_gripper_reading_and_8_cm(self):
        f = front()
        self.assertAlmostEqual(f.cm, 17.3)
        self.assertEqual((f.source, f.holding), ("gripper", False))

    def test_with_the_arm_up_it_is_the_ultrasonic(self):
        for shoulder in (40, 90, 139):
            f = front(shoulder=shoulder, ultrasonic=18.0)
            self.assertEqual((f.cm, f.source), (18.0, "ultrasonic"), shoulder)

    def test_down_starts_at_140_degrees(self):
        self.assertEqual(front(shoulder=140).source, "gripper")

    def test_nothing_in_the_gripper_sensors_range_is_nothing_ahead(self):
        f = front(tof_mm=None)
        self.assertEqual((f.cm, f.source, f.holding), (None, "gripper", False))

    def test_something_in_the_jaws_is_not_an_obstacle(self):
        for mm in (30, 80):
            f = front(tof_mm=mm)
            self.assertEqual((f.cm, f.holding), (None, True), mm)
        self.assertFalse(front(tof_mm=81).holding)

    def test_without_a_fresh_gripper_reading_the_ultrasonic_is_used(self):
        f = front(fresh=False)
        self.assertEqual((f.cm, f.source), (2.4, "ultrasonic"))


class DashboardFrontTest(unittest.TestCase):
    """The card and the safety stops, on the real window with the car faked."""

    @classmethod
    def setUpClass(cls):
        try:
            cls.root = tk.Tk()
        except tk.TclError as e:
            raise unittest.SkipTest(f"no display for Tk: {e}")
        cls.root.withdraw()

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()

    def setUp(self):
        patches = [mock.patch.object(dashboard, "CameraWorker", FakeCamera), mock.patch.object(dashboard, "DetectorWorker", FakeDetector),
                   mock.patch.object(dashboard.Dashboard, "_pump", lambda self: None), mock.patch.object(sys, "argv", ["dashboard.py", "--no-ble"])]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.win = tk.Toplevel(self.root)
        self.app = dashboard.Dashboard(self.win)
        self.win.geometry("1400x900+3000+3000")
        self.addCleanup(self.win.destroy)
        self.win.update()

    def readings(self, shoulder, ultrasonic, gripper_mm):
        self.app.servo_scales[2].set(shoulder)
        self.app._show_distance(ultrasonic)
        self.app._show_tof(gripper_mm)
        self.win.update()
        return self.app.dist_var.get(), self.app.dist_note.get(), self.app.dist_from.get()

    def test_arm_down_the_main_value_is_the_gripper_and_both_are_shown(self):
        value, note, detail = self.readings(DOWN, 2.4, 93)
        self.assertEqual((value, note), ("17", "OBSTACLE CLOSE"))
        self.assertIn("gripper 9.3+8", detail)
        self.assertEqual(self.app.us_var.get(), "Ultrasonic 2 cm")    # small, beside the gripper's reading in the title row

    def test_arm_up_the_main_value_is_the_ultrasonic_and_both_are_shown(self):
        value, note, detail = self.readings(UP, 18.0, 856)
        self.assertEqual((value, note), ("18", "OBSTACLE CLOSE"))
        self.assertIn("ultrasonic", detail)
        self.assertEqual(self.app.us_var.get(), "Ultrasonic 18 cm")
        self.assertIn("856 mm", self.app.tof_var.get())

    def test_arm_down_with_nothing_in_front(self):
        value, note, detail = self.readings(DOWN, 2.4, -1)
        self.assertEqual((value, note), ("--", "nothing ahead"))
        self.assertIn("gripper", detail)
        self.assertEqual(self.app.us_var.get(), "Ultrasonic 2 cm")

    def test_arm_down_with_a_ball_in_the_jaws(self):
        value, note, detail = self.readings(DOWN, 2.4, 66)
        self.assertEqual((value, note), ("--", "holding"))
        self.assertIn("6.6 cm", detail)

    def test_moving_the_shoulder_changes_what_is_shown_at_once(self):
        self.readings(UP, 2.4, 93)
        self.assertEqual(self.app.dist_var.get(), "2")
        self.app.servo_scales[2].set(DOWN)
        self.win.update()
        self.assertEqual(self.app.dist_var.get(), "17")

    def test_the_card_is_no_taller_and_the_detail_fits(self):
        for width in (1400, 1100):
            self.win.geometry(f"{width}x900+3000+3000")
            self.readings(DOWN, 123.0, 1199)
            self.assertLessEqual(self.win.winfo_reqheight(), 880, width)
            number, detail = self.app.dist_label, self.app.dist_detail
            self.assertEqual(detail.winfo_width(), detail.winfo_reqwidth(), f"squeezed at {width} px")
            self.assertGreater(detail.winfo_rootx(), number.winfo_rootx() + number.winfo_width())        # beside the number

    def test_no_echo_shows_as_dashes_in_the_title_row(self):
        self.readings(UP, -1, 300)
        self.assertEqual(self.app.us_var.get(), "Ultrasonic --")

    def test_the_title_row_never_overlaps_and_keeps_both_numbers(self):
        for width in (1600, 1400, 1100, 900, 760):
            self.win.geometry(f"{width}x900+3000+3000")
            self.readings(UP, 123.0, 54)
            title, us, grip = self.app.tof_title, self.app.us_label, self.app.tof_label
            self.assertLessEqual(title.winfo_x() + title.winfo_reqwidth(), us.winfo_x(), f"covers the title at {width} px")
            self.assertLessEqual(us.winfo_x() + us.winfo_width(), grip.winfo_x(), f"the two overlap at {width} px")
            self.assertIn("123", self.app.us_shown.get())
            self.assertIn("54", self.app.tof_shown.get())
        self.win.geometry("1600x900+3000+3000")
        self.win.update()
        self.assertEqual(self.app.us_shown.get(), "Ultrasonic 123 cm")              # in full where there is room

    def hand(self, shoulder, ultrasonic, gripper_mm):
        self.readings(shoulder, ultrasonic, gripper_mm)
        return dashboard.Dashboard._distance_ahead(self.app, time.monotonic())

    def test_hand_driving_stops_for_the_same_distance(self):
        self.assertAlmostEqual(self.hand(DOWN, 2.4, 300), 38.0)
        self.assertIsNone(self.hand(DOWN, 2.4, -1))                   # clear: it may drive
        self.assertIsNone(self.hand(DOWN, 2.4, 60))                   # holding: it may drive
        self.assertAlmostEqual(self.hand(UP, 18.0, 300), 18.0)

    def test_hand_driving_falls_back_when_the_gripper_reading_is_old(self):
        self.readings(DOWN, 2.4, 300)
        self.app.tof_stamp = time.monotonic() - 10
        self.assertEqual(dashboard.Dashboard._distance_ahead(self.app, time.monotonic()), 2.4)

    def test_path_driving_uses_the_same_distance(self):
        self.readings(DOWN, 2.4, 300)
        self.assertAlmostEqual(self.app.runner.get_dist(), 38.0)
        self.app.servo_scales[2].set(UP)
        self.assertEqual(self.app.runner.get_dist(), 2.4)

    def test_collect_still_reads_the_ultrasonic_itself(self):
        self.readings(DOWN, 14.0, 300)
        world = dashboard.DashboardWorld(self.app, types.SimpleNamespace(ball=lambda: None))
        self.assertEqual(world.reading().cm, 14.0)                    # the grab spot was taught with the ultrasonic


if __name__ == "__main__":
    unittest.main()
