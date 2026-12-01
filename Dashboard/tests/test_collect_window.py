import sys
import tempfile
import time
import tkinter as tk
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.ball_detector import Detection, DetectionResult  # noqa: E402
from helpers.grab_spot import GrabSpot, load_spot  # noqa: E402
from helpers.moves import arm_step, new_move, save_move, wait_step  # noqa: E402
from test_moves import FakeCar  # noqa: E402

ROOT = None
BOX = (300, 300, 340, 340)               # centre x = 320 of 640 -> 0.5, bottom edge 340


def setUpModule():
    global ROOT
    try:
        ROOT = tk.Tk()
    except tk.TclError as e:
        raise unittest.SkipTest(f"no display for Tk: {e}")
    ROOT.withdraw()


def tearDownModule():
    if ROOT is not None:
        ROOT.destroy()


class FakeDetector:
    def __init__(self):
        self.enabled, self.conf, self.error, self.result = False, 0.5, "", None

    def latest_frame(self):
        return self.result


def make_app():
    app = types.SimpleNamespace(root=ROOT, moves_window=None, collect_window=None, detector=FakeDetector(), distance_model=None,
                                grab_spot=None, dist_cm=None, dist_stamp=None, detect_var=tk.BooleanVar(master=ROOT),
                                tracker=types.SimpleNamespace(heading=0.0), wheel_cm=None, tof_mm=None, tof_stamp=None)
    app._button = lambda parent, text, command, **kw: tk.Button(parent, text=text, command=command)
    return app


class HomingCar(FakeCar):
    """The fake car, which also knows where it is and can be told to drive back to a place."""

    def __init__(self):
        super().__init__()
        self.place = (5.0, 7.0, 30.0)

    def position(self):
        return self.place

    def start_return(self, x, y, heading):
        self.calls.append(("start_return", x, y, heading))
        self.busy = True
        return True


class CollectWindowTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.app = make_app()
        self.car = HomingCar()
        self.log_path = self.dir / "collect_log.txt"
        self.window = dashboard.CollectWindow(self.app, self.car, moves_dir=self.dir, log_path=self.log_path)
        self.addCleanup(self.window.close)
        self.now = time.monotonic()
        self.frame = 0

    def feed(self, boxes=(BOX,), n=1):
        """n detector results at the current time, ticked into the window."""
        for _ in range(n):
            self.frame += 1
            dets = [Detection(0.9, *b) for b in boxes]
            self.app.detector.result = DetectionResult(self.frame, dets, 30.0, self.now, 640, 480)
            self.window.tick(self.now)

    def reading(self, cm, age=0.0):
        self.app.dist_cm, self.app.dist_stamp = cm, self.now - age

    def steady(self):
        self.feed(n=3)

    def write_move(self, name="pick", steps=None, bad=False):
        move = new_move(name)
        move["steps"] = [arm_step({1: (200, 30)})] if bad else (steps if steps is not None else [wait_step(0.1)])
        save_move(self.dir / f"{name}.json", move)

    def ready_to_collect(self):
        self.app.grab_spot = GrabSpot(0.5, 16.0)
        self.write_move()
        self.write_move("release")
        self.window.select_move("pick")
        self.window.release_var.set("release")

    def run_until_picked(self):
        """Collect with a ball right in the pick range, until the approach is over."""
        self.assertTrue(self.window.collect(self.now))
        self.car.place = (-20.0, 60.0, 75.0)                          # the car ends somewhere else
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        self.assertIs(self.window.approach.ok, True)

    def run_for(self, seconds):
        for _ in range(int(seconds * 10)):
            self.now += 0.1
            self.feed(boxes=())

    def returns(self):
        return [c for c in self.car.calls if c[0] == "start_return"]

    # ---- the moves chosen from the start ----
    def reopened(self, *moves):
        """The window opened again with these move files already there."""
        for name in moves:
            self.write_move(name)
        self.window.close()
        self.window = dashboard.CollectWindow(self.app, self.car, moves_dir=self.dir, log_path=self.log_path)
        self.addCleanup(self.window.close)
        return self.window

    def test_the_pick_up_and_release_moves_are_chosen_from_the_start(self):
        window = self.reopened("gripper_warmup", "pick", "release")
        self.assertEqual((window.move_var.get(), window.release_var.get()), ("pick", "release"))
        self.assertEqual(window.move["name"], "pick")
        self.assertIn("Detect paper balls", window.status_var.get())         # the first hint is still what it says

    def test_the_moves_it_chooses_are_there_in_the_project(self):
        moves = Path(__file__).resolve().parents[1] / "moves"
        for name in (dashboard.PICK_MOVE, dashboard.RELEASE_MOVE):
            self.assertTrue((moves / f"{name}.json").exists(), name)  # renaming a move must not leave Collect pointing nowhere

    def test_without_those_files_nothing_is_chosen(self):
        window = self.reopened("other")
        self.assertEqual((window.move_var.get(), window.release_var.get(), window.move), ("", "", None))

    def test_collect_works_straight_away(self):
        window = self.reopened("pick", "release")
        self.app.grab_spot = GrabSpot(0.5, 16.0)
        self.assertTrue(window.collect(self.now))

    def test_the_release_move_that_is_chosen_is_the_one_it_plays(self):
        self.ready_to_collect()
        self.write_move("drop", steps=[wait_step(0.3)])
        self.window.release_var.set("drop")
        self.run_until_picked()
        self.run_for(0.2)
        self.assertEqual(self.window.delivery.release_move["name"], "drop")

    def test_ticked_with_no_release_move_chosen_it_says_so(self):
        self.ready_to_collect()
        self.window.release_var.set("")
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("release move", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])

    # ---- bringing the ball back ----
    def test_bringing_the_ball_back_is_ticked_by_default(self):
        self.assertTrue(self.window.bring_var.get())

    def test_after_the_pick_it_drives_back_to_where_collect_was_pressed(self):
        self.ready_to_collect()
        self.run_until_picked()
        self.run_for(0.2)
        self.assertEqual(self.returns(), [("start_return", 5.0, 7.0, 30.0)])
        self.assertTrue(self.window.active)
        self.assertFalse(self.window.collect(self.now))               # still busy
        self.car.busy = False                                         # arrived
        self.run_for(4.0)
        self.assertFalse(self.window.active)
        self.assertIn("released", self.window.status_var.get())
        text = self.log_path.read_text(encoding="utf-8")
        for part in ("driving back", "releasing", "released"):
            self.assertIn(part, text)

    def test_unticked_it_stops_after_the_pick(self):
        self.ready_to_collect()
        (self.dir / "release.json").unlink()                          # not needed then
        self.window.bring_var.set(False)
        self.run_until_picked()
        self.run_for(1.0)
        self.assertEqual(self.returns(), [])
        self.assertFalse(self.window.active)

    def test_ticked_it_needs_a_release_move_that_plays(self):
        self.ready_to_collect()
        (self.dir / "release.json").unlink()
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("release", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])

    def test_stop_ends_the_way_back(self):
        self.ready_to_collect()
        self.run_until_picked()
        self.run_for(0.2)
        self.window.stop()
        self.assertFalse(self.window.active)
        self.assertIn(("stop",), self.car.calls)
        self.assertIn("stopped by you", self.window.status_var.get())

    def test_a_pick_that_fails_does_not_drive_back(self):
        self.ready_to_collect()
        self.assertTrue(self.window.collect(self.now))
        self.window.stop()
        self.run_for(1.0)
        self.assertEqual(self.returns(), [])

    # ---- calibration ----
    def test_record_needs_a_steady_ball(self):
        self.assertFalse(self.window.record_sample(40))
        self.assertIn("ball", self.window.status_var.get())
        self.steady()
        self.assertTrue(self.window.record_sample(40))
        self.assertEqual(self.window.samples, [(40.0, 340.0)])

    def test_clear_samples(self):
        self.steady()
        self.window.record_sample(40)
        self.window.clear_samples()
        self.assertEqual(self.window.samples, [])

    def test_fit_and_save(self):
        path = self.dir / "c.json"
        self.window.samples = [(20.0, 300.0), (40.0, 250.0), (80.0, 225.0)]
        self.assertTrue(self.window.fit_and_save(path))
        self.assertTrue(path.exists())
        self.assertAlmostEqual(self.app.distance_model.distance_cm(250), 40.0, places=3)
        self.window.samples = [(20.0, 300.0), (40.0, 250.0)]
        self.assertFalse(self.window.fit_and_save(self.dir / "d.json"))
        self.assertIn("3", self.window.status_var.get())
        self.assertFalse((self.dir / "d.json").exists())

    # ---- grab spot ----
    def test_set_grab_spot(self):
        path = self.dir / "spot.json"
        self.steady()
        self.reading(16.0)
        self.assertTrue(self.window.set_grab_spot(path, now=self.now))
        spot = load_spot(path)
        self.assertEqual((spot.x_ratio, spot.ultrasonic_cm), (0.5, 16.0))
        self.assertEqual(self.app.grab_spot, spot)

    def test_grab_spot_needs_a_ball_and_a_good_reading(self):
        path = self.dir / "spot.json"
        self.reading(16.0)
        self.assertFalse(self.window.set_grab_spot(path, now=self.now))            # no ball yet
        self.steady()
        self.reading(None)
        self.assertFalse(self.window.set_grab_spot(path, now=self.now))            # no echo
        self.reading(16.0, age=3.0)
        self.assertFalse(self.window.set_grab_spot(path, now=self.now))            # an old reading
        self.app.dist_stamp = None
        self.assertFalse(self.window.set_grab_spot(path, now=self.now))            # never a reading
        self.assertFalse(path.exists())
        self.assertIsNone(self.app.grab_spot)

    def test_grab_spot_keeps_the_camera_estimate_when_calibrated(self):
        self.app.distance_model = dashboard.DistanceModel.fit([(20, 300), (40, 250), (80, 225)])
        self.app.distance_model.points = []
        self.steady()
        self.reading(16.0)
        self.assertTrue(self.window.set_grab_spot(self.dir / "s.json", now=self.now))
        self.assertAlmostEqual(self.app.grab_spot.camera_cm, self.app.distance_model.distance_cm(340), places=6)

    # ---- collect ----
    def test_move_names_lists_the_json_files(self):
        self.write_move("b")
        self.write_move("a")
        (self.dir / "notes.txt").write_text("x")
        self.assertEqual(self.window.move_names(), ["a", "b"])

    def test_collect_refuses(self):
        self.steady()
        self.reading(40)

        def refused(message):
            self.assertFalse(self.window.collect(self.now), msg=message)
            self.assertEqual(self.car.calls, [], msg=message)

        refused("no grab spot")
        self.app.grab_spot = GrabSpot(0.5, 16.0)
        refused("no move selected")
        self.write_move("bad", bad=True)
        self.window.select_move("bad")
        refused("a move with errors")
        self.write_move()
        self.write_move("release")
        self.window.select_move("pick")
        self.window.release_var.set("release")
        self.car.connected_flag = False
        refused("not connected")
        self.car.connected_flag = True
        self.assertTrue(self.window.collect(self.now))
        self.car.calls.clear()
        self.assertFalse(self.window.collect(self.now))                            # already running
        self.assertEqual(self.car.calls, [])

    def test_collect_tells_the_tracker_where_the_grab_line_is(self):
        self.ready_to_collect()
        self.app.grab_spot = GrabSpot(0.62, 16.0)
        self.assertTrue(self.window.collect(self.now))
        self.assertEqual(self.window.tracker.aim, 0.62)

    def test_collect_runs_to_the_move(self):
        self.ready_to_collect()
        self.window.bring_var.set(False)                              # the pick alone (bringing back has its own tests)
        self.assertTrue(self.window.collect(self.now))
        self.assertTrue(self.app.detector.enabled)
        self.assertTrue(self.app.detect_var.get())
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))                    # picked: the ball is not on the floor any more
            if not self.window.approach.active:
                break
        self.assertIs(self.window.approach.ok, True)
        self.assertTrue(self.window.status_var.get().endswith("Done: picked") or "Done" in self.window.status_var.get())
        self.assertEqual([c for c in self.car.calls if c[0] == "start_drive"], [])

    def test_collect_plays_the_move_as_it_is_in_the_file_now(self):
        # the move was edited and saved (in the Moves window) after it was chosen here: Collect must not play the old copy
        self.ready_to_collect()
        self.write_move("pick", steps=[wait_step(0.1), wait_step(0.2)])
        self.assertTrue(self.window.collect(self.now))
        self.assertEqual(len(self.window.approach.move["steps"]), 2)

    def test_collect_refuses_when_the_move_file_became_invalid(self):
        self.ready_to_collect()
        self.write_move("pick", bad=True)
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("will not play", self.window.status_var.get())

    def test_every_run_is_written_to_a_log_file(self):
        self.ready_to_collect()
        self.window.collect(self.now)
        for _ in range(12):
            self.now += 0.1
            self.reading(40)
            self.feed()
        self.window.stop()
        text = self.log_path.read_text(encoding="utf-8")
        self.assertIn("Collect started", text)
        self.assertIn("pick", text)                                   # the move's name
        self.assertIn("front 40.0 cm", text)                          # what a decision was made from
        self.assertIn("Stopped: stopped by you", text)                # why it ended

    def test_the_log_carries_the_camera_gyro_wheels_and_gripper(self):
        self.app.tracker.heading, self.app.wheel_cm = -12.5, (101.0, 99.5)
        self.app.tof_mm, self.app.tof_stamp = 143, self.now
        self.ready_to_collect()
        self.window.collect(self.now)
        for _ in range(12):
            self.now += 0.1
            self.reading(40)
            self.feed()
        self.window.stop()
        text = self.log_path.read_text(encoding="utf-8")
        for part in ("step 1", "50% across", "box 40x40 px", "sure 90%", "pictures: 50-50%", "heading -12.5",
                     "wheels L 101.0 R 99.5 cm", "gripper 143 mm", "decided: drive forward", "result : drove"):
            self.assertIn(part, text)

    def test_the_gripper_sensor_in_words(self):
        self.assertEqual(self.window.world.telemetry().gripper, "no readings")
        self.app.tof_stamp = self.now
        self.assertEqual(self.window.world.telemetry().gripper, "out of range")
        self.app.tof_mm = 38
        self.assertEqual(self.window.world.telemetry().gripper, "38 mm")

    def test_what_the_gripper_holds_is_told_from_a_fresh_reading(self):
        world, since = self.window.world, self.now
        self.assertIsNone(world.gripper_holds(since))                 # no reading at all
        for mm, holds in ((43, True), (80, True), (81, False), (914, False), (None, False)):       # None = out of range
            self.app.tof_mm, self.app.tof_stamp = mm, since + 0.1
            self.assertIs(world.gripper_holds(since), holds, mm)
        self.app.tof_mm, self.app.tof_stamp = 43, since - 0.1         # a reading from before: says nothing about now
        self.assertIsNone(world.gripper_holds(since))

    def test_move_steps_are_logged_with_the_front_and_gripper_readings(self):
        self.car.sensors = "front 16.0 cm, gripper 38 mm"
        self.ready_to_collect()
        self.window.collect(self.now)
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        moves = "\n".join(line for line in self.log_path.read_text(encoding="utf-8").splitlines() if " move: " in line)
        for part in ("step 1/1: Wait: 0.1 s", "before : front 16.0 cm, gripper 38 mm", "done after"):
            self.assertIn(part, moves)

    def test_long_log_lines_are_wrapped_in_the_window(self):
        self.app.tracker.heading, self.app.wheel_cm = -1234.5, (1010.0, 990.5)
        self.ready_to_collect()
        self.window.collect(self.now)
        for _ in range(12):
            self.now += 0.1
            self.reading(40)
            self.feed()
        shown = self.window.log_box.get(0, "end")
        self.assertTrue(any("camera :" in line for line in shown))
        self.assertTrue(all(len(line) <= 100 for line in shown), max(shown, key=len))

    def test_a_log_file_that_cannot_be_written_does_not_break_collect(self):
        self.window.log_path = self.dir / "no_such_folder" / "x" / "log.txt"
        self.ready_to_collect()
        self.assertTrue(self.window.collect(self.now))

    def test_stop_ends_collect_and_stops_the_car(self):
        self.ready_to_collect()
        self.window.collect(self.now)
        for _ in range(12):                                                        # far away: it hops
            self.now += 0.1
            self.reading(40)
            self.feed()
        self.assertIn("start_drive", self.car.kinds())
        self.window.stop()
        self.assertFalse(self.window.approach.active)
        self.assertIn(("stop",), self.car.calls)

    def test_close_stops_it(self):
        self.ready_to_collect()
        self.window.collect(self.now)
        approach = self.window.approach
        self.window.close()
        self.assertFalse(approach.active)
        self.assertIn(("stop",), self.car.calls)
        self.assertIsNone(self.app.collect_window)


class WheelReadingTest(unittest.TestCase):
    def test_the_dashboard_keeps_the_newest_wheel_distances(self):
        text = types.SimpleNamespace(set=lambda value: None)
        app = types.SimpleNamespace(_enc_ignore_until=0.0, tracker=types.SimpleNamespace(feed_encoder=lambda avg, stamp: None),
                                    enc_dist_var=text, enc_speed_var=text, enc_wheels_var=text, wheel_cm=None,
                                    odometer=dashboard.Odometer(), path_settings=dashboard.PathSettings(), drive_state=0)
        app.tracker.cmd = "S"
        dashboard.Dashboard._show_encoder(app, 12.5, 13.0, 0.0, 0.0, 5.0)
        self.assertEqual(app.wheel_cm, (12.5, 13.0))


if __name__ == "__main__":
    unittest.main()
