"""Calibrating the camera's distances by the car itself: it reverses in steps from a ball put 20 cm from the lens and records the
ball's place in the picture at each stop (helpers/camera_calibration.py), and the Collect window that runs it."""
import sys
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.ball_approach import Ball  # noqa: E402
from helpers.camera_calibration import Calibration  # noqa: E402
from helpers.ball_distance import load_model  # noqa: E402
from test_collect_window import CollectBase, HomingCar, setUpModule, tearDownModule  # noqa: E402,F401
from test_moves import FakeCar  # noqa: E402

A, B = 1.0 / (480 * 7.7), -0.25 / 7.7           # the pretend camera's curve: 1 / distance = A x row + B


def row_at(distance_cm):
    """The picture row where a ball `distance_cm` from the lens has its bottom edge."""
    return (1.0 / distance_cm - B) / A


class World:
    def __init__(self):
        self.row, self.stamp, self.visible, self.frame = 140.0, 0.0, True, 0.0

    def ball(self):
        return Ball(0.5, self.row, self.stamp) if self.visible else None

    def frame_stamp(self):
        return self.frame


class Car(FakeCar):
    """Drives back as asked, a second after the command, covering `gain` of it. Its y is how far forward of the start it is."""

    def __init__(self, clock):
        super().__init__()
        self.clock, self.y, self.gain, self.asked, self.since = clock, 0.0, 1.0, 0.0, 0.0

    def position(self):
        return (0.0, self.y, 0.0)

    def start_drive(self, cm, speed, assist):
        self.since, self.asked = self.clock(), cm
        return super().start_drive(cm, speed, assist)

    def drives(self):
        return [c[1] for c in self.calls if c[0] == "start_drive"]


class Rig(unittest.TestCase):
    """A ball first_cm from the lens, a car that reverses on command, and a picture every tenth of a second."""
    FIRST = 20.0

    def setUp(self):
        self.now = 100.0
        self.world, self.car = World(), Car(lambda: self.now)
        self.saved = []
        self.cal = Calibration(self.world, self.car, self.FIRST, save=self.saved.append)
        self.jitter = {}                                          # distance -> pixels the picture is off at that distance
        self.ball_visible_until = 1e9                             # the ball is not seen farther than this

    def distance(self):
        return self.FIRST - self.car.y

    def step(self, pictures=True):
        self.now += 0.1
        if self.car.busy and self.now >= self.car.since + 1.0:
            self.car.y += self.car.asked * self.car.gain
            self.car.busy = False
        if pictures:
            d = self.distance()
            self.world.stamp = self.world.frame = self.now
            self.world.visible = d <= self.ball_visible_until
            self.world.row = row_at(d) + self.jitter.get(round(d), 0.0)
        self.cal.tick(self.now)

    def go(self, seconds=300.0, pictures=True):
        for _ in range(int(seconds * 10)):
            if not self.cal.active:
                return
            self.step(pictures)
        self.fail(f"still going: {self.cal.status}")

    def start(self):
        self.assertTrue(self.cal.start(self.now))


class CalibrationTest(Rig):
    def test_the_first_point_is_taken_with_the_car_still_at_the_distance_given(self):
        self.start()
        for _ in range(25):
            self.step()
        self.assertEqual(self.cal.samples[0][0], 20.0)
        self.assertAlmostEqual(self.cal.samples[0][1], row_at(20.0), places=3)
        self.assertEqual(self.car.drives()[:1], [-10.0])

    def test_it_drives_back_in_steps_and_goes_no_farther_than_150_cm(self):
        self.start()
        self.go()
        self.assertEqual(self.car.drives(), [-10.0] * 6 + [-20.0] * 4 + [-10.0])
        self.assertEqual([d for d, _ in self.cal.samples], [20, 30, 40, 50, 60, 70, 80, 100, 120, 140, 160, 170])
        self.assertEqual(self.car.kinds().count("stop"), 0)
        self.assertIs(self.cal.ok, True)

    def test_a_drive_that_goes_short_counts_as_the_distance_it_really_went(self):
        self.car.gain = 0.95
        self.start()
        for _ in range(60):
            self.step()
        self.assertAlmostEqual(self.cal.samples[1][0], 20.0 + 9.5)

    def test_it_fits_and_saves_the_curve(self):
        self.start()
        self.go()
        (model,) = self.saved
        for d in (20, 45, 80, 120, 160):
            self.assertAlmostEqual(model.distance_cm(row_at(d)), d, delta=0.05)
        self.assertLess(self.cal.worst_cm, 0.05)
        self.assertIn("worst point is off by", self.cal.status)
        self.assertIsNotNone(self.cal.model)

    def test_a_picture_from_before_the_car_stood_still_does_not_count(self):
        self.start()
        self.step()
        self.world.stamp = self.now                               # this picture, and no newer one
        for _ in range(30):
            self.now += 0.1
            self.world.frame = self.now                           # the camera goes on, but the ball's last steady picture is old
            self.cal.tick(self.now)
        self.assertEqual(self.cal.samples, [])

    def test_when_the_ball_is_lost_it_ends_with_the_points_so_far(self):
        self.ball_visible_until = 85.0
        self.start()
        self.go()
        self.assertEqual([d for d, _ in self.cal.samples], [20, 30, 40, 50, 60, 70, 80])
        self.assertIs(self.cal.ok, True)
        self.assertEqual(len(self.saved), 1)
        self.assertEqual(self.car.kinds().count("stop"), 0)

    def test_fewer_than_three_points_are_not_enough(self):
        self.ball_visible_until = 35.0
        self.start()
        self.go()
        self.assertIs(self.cal.ok, False)
        self.assertIn("at least 3", self.cal.status)
        self.assertEqual(self.saved, [])

    def test_a_ball_that_is_not_seen_at_all_never_drives_the_car(self):
        self.ball_visible_until = 5.0
        self.start()
        self.go()
        self.assertIs(self.cal.ok, False)
        self.assertEqual(self.car.drives(), [])
        self.assertIn("not seen", self.cal.status)

    def test_a_point_far_off_is_said_to_need_another_try(self):
        self.jitter = {80: 25.0}
        self.start()
        self.go()
        self.assertGreater(self.cal.worst_cm, 5.0)
        self.assertIn("try again", self.cal.status)

    def test_a_refused_drive_ends_it_with_the_car_stopped(self):
        self.start()
        self.car.start_result = False
        self.go()
        self.assertIs(self.cal.ok, False)
        self.assertIn("drive", self.cal.status)
        self.assertEqual(self.saved, [])

    def test_a_drive_that_fails_ends_it_with_the_car_stopped(self):
        self.car.motion_result, self.car.why = False, "the car gave up"
        self.start()
        self.go()
        self.assertIs(self.cal.ok, False)
        self.assertIn("the car gave up", self.cal.status)
        self.assertEqual(self.car.kinds().count("stop"), 1)

    def test_stop_ends_it_and_stops_the_car(self):
        self.start()
        for _ in range(30):
            self.step()
        self.cal.abort("stopped by you")
        self.assertFalse(self.cal.active)
        self.assertIs(self.cal.ok, False)
        self.assertEqual(self.car.kinds().count("stop"), 1)
        before = len(self.car.calls)
        for _ in range(30):
            self.step()
        self.assertEqual(len(self.car.calls), before)               # and nothing more is asked of the car

    def test_a_car_that_disconnects_ends_it(self):
        self.start()
        for _ in range(30):
            self.step()
        self.car.connected_flag = False
        self.step()
        self.assertFalse(self.cal.active)
        self.assertIn("disconnected", self.cal.status)

    def test_no_camera_pictures_for_ten_seconds_ends_it(self):
        self.start()
        self.go(pictures=False)
        self.assertIs(self.cal.ok, False)
        self.assertIn("camera", self.cal.status)
        self.assertEqual(self.car.drives(), [])

    def test_it_cannot_start_twice_or_without_a_car(self):
        self.start()
        self.assertFalse(self.cal.start(self.now))
        other = Calibration(self.world, self.car, 20.0)
        self.car.connected_flag = False
        self.assertFalse(other.start(self.now))

    def test_the_log_says_each_point(self):
        self.start()
        self.go()
        text = "\n".join(self.cal.log)
        self.assertIn("point 1: ball 20 cm", text)
        self.assertIn("driving back 10 cm", text)



class RevCar(HomingCar):
    """The window's fake car, which reverses on command."""

    def __init__(self, clock):
        super().__init__()
        self.clock, self.y, self.asked, self.since = clock, 0.0, 0.0, 0.0

    def position(self):
        return (0.0, self.y, 0.0)

    def start_drive(self, cm, speed, assist):
        self.since, self.asked = self.clock(), cm
        return super().start_drive(cm, speed, assist)


class WindowTest(CollectBase):
    FIRST = 20.0

    def setUp(self):
        super().setUp()
        self.car = RevCar(lambda: self.now)
        self.window.car = self.car
        self.app.lines_var = tk.BooleanVar(master=self.app.root)
        self.file = self.dir / "ball_calibration.json"

    def box_at(self, distance):
        y2 = row_at(distance)
        return (300, y2 - 40, 340, y2)

    def drive_on(self, seconds=300.0):
        for _ in range(int(seconds * 10)):
            self.now += 0.1
            if self.car.busy and self.now >= self.car.since + 1.0:
                self.car.y += self.car.asked
                self.car.busy = False
            self.feed(boxes=(self.box_at(self.FIRST - self.car.y),))
            if not self.window.calibration.active:
                return
        self.fail(f"still going: {self.window.status_var.get()}")

    def test_the_row_for_it_is_in_the_first_step_and_says_20_cm(self):
        self.assertEqual(self.window.first_var.get(), "20")
        self.assertEqual(self.window.calibrate_button.cget("text"), "Calibrate by driving back")

    def test_a_distance_that_is_not_one_is_refused_with_a_message(self):
        for bad in ("", "abc", "0", "3", "500"):
            self.assertFalse(self.window.calibrate_by_driving(bad, self.now, self.file), bad)
            self.assertIn("5 to 100 cm", self.window.status_var.get())
        self.assertEqual(self.car.drives() if hasattr(self.car, "drives") else [], [])
        self.assertFalse(self.window.active)

    def test_a_car_that_is_not_connected_is_refused(self):
        self.car.connected_flag = False
        self.assertFalse(self.window.calibrate_by_driving(20, self.now, self.file))
        self.assertIn("not connected", self.window.status_var.get())

    def test_a_run_ends_with_the_model_kept_listed_and_the_lines_on(self):
        self.app.detect_var.set(False)
        self.assertTrue(self.window.calibrate_by_driving(self.FIRST, self.now, self.file))
        self.assertTrue(self.app.detect_var.get())
        self.assertTrue(self.window.active)
        self.drive_on()
        self.assertFalse(self.window.active)
        self.assertIsNotNone(self.app.distance_model)
        self.assertAlmostEqual(self.app.distance_model.distance_cm(row_at(100.0)), 100.0, delta=0.1)
        self.assertAlmostEqual(load_model(self.file).distance_cm(row_at(60.0)), 60.0, delta=0.1)
        self.assertEqual(self.window.samples_box.size(), 12)
        self.assertIn("off by", self.window.samples_box.get(0))
        self.assertTrue(self.app.lines_var.get())
        self.assertIn("Calibrated from 12 points", self.window.status_var.get())

    def test_a_failed_run_leaves_the_old_calibration_alone(self):
        old = object()
        self.app.distance_model = old
        self.assertTrue(self.window.calibrate_by_driving(self.FIRST, self.now, self.file))
        self.car.start_result = False
        self.drive_on()
        self.assertIs(self.app.distance_model, old)
        self.assertFalse(self.file.exists())

    def test_stop_ends_it_and_stops_the_car(self):
        self.window.calibrate_by_driving(self.FIRST, self.now, self.file)
        for _ in range(30):
            self.now += 0.1
            self.feed(boxes=(self.box_at(self.FIRST),))
        self.window.stop()
        self.assertFalse(self.window.active)
        self.assertEqual(self.car.kinds().count("stop"), 1)
        self.assertIn("Stopped", self.window.status_var.get())

    def test_a_second_press_or_collect_meanwhile_is_refused(self):
        self.assertTrue(self.window.calibrate_by_driving(self.FIRST, self.now, self.file))
        self.assertFalse(self.window.calibrate_by_driving(self.FIRST, self.now, self.file))
        self.ready_to_collect()
        self.assertFalse(self.window.collect(self.now))

    def test_the_button_asks_whether_the_floor_behind_is_clear(self):
        with mock.patch.object(dashboard.messagebox, "askokcancel", return_value=False) as ask:
            self.window.calibrate_button.invoke()
        self.assertIn("behind", ask.call_args.args[1])
        self.assertFalse(self.window.active)
        with mock.patch.object(dashboard.messagebox, "askokcancel", return_value=True):
            self.window.calibrate_button.invoke()
        self.assertTrue(self.window.active)


if __name__ == "__main__":
    unittest.main()
