import math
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
from helpers.ball_approach import Ball  # noqa: E402
from helpers.ball_detector import Detection, DetectionResult  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.goal_area import Goal, forward, heading_to, release_pose  # noqa: E402
from helpers.work_area import WorkArea, inset  # noqa: E402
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
                                tracker=types.SimpleNamespace(heading=0.0, x=0.0, y=0.0), wheel_cm=None, tof_mm=None, tof_stamp=None,
                                goal=None, dims=CarDims(), sim=None, work_area=None)
    app._button = lambda parent, text, command, **kw: tk.Button(parent, text=text, command=command)
    return app


class HomingCar(FakeCar):
    """The fake car, which also knows where it is and can be told to drive back to a place."""

    def __init__(self):
        super().__init__()
        self.place = (5.0, 7.0, 30.0)

    def position(self):
        return self.place

    def start_return(self, x, y, heading, *stage):
        self.calls.append(("start_return", x, y, heading) + stage)
        self.busy = True
        return True


class CollectBase(unittest.TestCase):
    """A Collect window with a fake car and detector, and the helpers to drive it."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.app = make_app()
        self.car = HomingCar()
        self.log_path = self.dir / "collect_log.txt"
        self.window = dashboard.CollectWindow(self.app, self.car, moves_dir=self.dir, log_path=self.log_path)
        self.window.memory_var.set(False)                               # these tests are of the plain search (the memory has its own)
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

    def reopened(self, *moves):
        """The window opened again with these move files already there."""
        for name in moves:
            self.write_move(name)
        self.window.close()
        self.window = dashboard.CollectWindow(self.app, self.car, moves_dir=self.dir, log_path=self.log_path)
        self.window.memory_var.set(False)                               # these tests are of the plain search (the memory has its own)
        self.addCleanup(self.window.close)
        return self.window


class CollectWindowTest(CollectBase):
    # ---- the moves chosen from the start ----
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


class GoalBase(CollectBase):
    """The helpers for Collect with a goal area."""

    def goal_collect(self, goal=Goal(0.0, 150.0, 20.0), keep=False):
        self.app.goal = goal
        self.ready_to_collect()
        self.window.release_to_var.set("goal")
        self.window.mode_var.set("auto" if keep else "count")
        self.window.count_var.set("1")
        self.window.home_var.set(False)                              # coming back has tests of its own

    def pose(self, x, y, heading=0.0):
        """Where the car is, for the fake car and for the camera's estimates alike."""
        self.car.place = (x, y, heading)
        self.app.tracker.x, self.app.tracker.y, self.app.tracker.heading = x, y, heading

    def approach_until_it_stops(self, approach):
        for _ in range(40):
            self.now += 0.1
            self.reading(40.0)
            self.feed()
            if not approach.active:
                return
        self.fail(approach.status)

    def run_search_step(self, boxes=()):
        for _ in range(45):
            self.now += 0.1
            self.reading(None)
            self.feed(boxes=boxes)
        self.car.busy = False


class GoalAreaTest(GoalBase):
    def test_a_picture_from_before_the_last_move_places_no_ball(self):                             # pending test 12
        self.goal_collect(goal=Goal(0.0, 100.0, 20.0))
        self.pose(0.0, 0.0)
        self.assertTrue(self.window.collect(self.now))
        approach = self.window.approach
        approach._ready_since = self.now                              # the car stopped now ...
        approach._last_ball = Ball(0.5, 300.0, self.now - 2.0, bottom_ratio=0.6)      # ... and the last ball was seen before
        self.assertIsNone(self.window.world.ball())
        self.window._note_block()
        self.assertIsNone(self.window._blocked_ball)

    def test_a_picture_from_after_the_car_stopped_places_the_ball(self):
        self.goal_collect(goal=Goal(0.0, 100.0, 20.0))
        self.pose(0.0, 0.0)
        self.assertTrue(self.window.collect(self.now))
        approach = self.window.approach
        approach._ready_since = self.now - 1.0
        approach._last_ball = Ball(0.5, 300.0, self.now, bottom_ratio=0.6)
        self.window._note_block()
        self.assertIsNotNone(self.window._blocked_ball)

    def test_it_releases_at_the_start_and_stops_after_one_ball_unless_told(self):
        self.assertEqual((self.window.release_to_var.get(), self.window.mode_var.get(), self.window.count_var.get(),
                          self.window.home_var.get()), ("start", "count", "1", True))

    def test_the_simulation_starts_with_the_goal_area_and_keeps_going(self):
        self.app.sim = object()
        window = self.reopened("pick", "release")
        self.assertEqual((window.release_to_var.get(), window.mode_var.get(), window.home_var.get()), ("goal", "auto", True))

    def test_without_a_goal_area_it_says_so_and_does_not_drive(self):
        self.goal_collect(goal=None)
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("goal area", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])

    def test_the_ball_is_taken_to_the_edge_of_the_goal_area(self):
        self.goal_collect()
        self.run_until_picked()                                       # the car ends at (-20, 60, 75)
        self.run_for(0.2)
        x, y, heading = release_pose((-20.0, 60.0, 75.0), self.app.goal, CarDims())
        ((_, gx, gy, gh, stage),) = self.returns()
        self.assertAlmostEqual(gx, x)
        self.assertAlmostEqual(gy, y)
        self.assertAlmostEqual(gh, heading)
        self.assertEqual(stage, 15.0)
        self.car.busy = False
        self.car.place = (x, y, heading)
        self.run_for(4.0)
        self.assertEqual(self.car.calls[-1], ("start_drive", -6.0, 50, 3))      # backs off before it turns anywhere
        self.car.busy = False
        self.run_for(0.2)
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Done: released in the goal area")

    def test_released_at_the_start_the_goal_area_changes_nothing_about_the_way(self):
        self.app.goal = Goal(0.0, 150.0, 20.0)
        self.ready_to_collect()
        self.run_until_picked()
        self.run_for(0.2)
        self.assertEqual(self.returns(), [("start_return", 5.0, 7.0, 30.0)])

    def test_picked_inside_the_keep_out_it_backs_out_first(self):
        self.goal_collect(goal=Goal(0.0, 150.0, 20.0))
        self.assertTrue(self.window.collect(self.now))
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if self.window.approach._state == "verifying":
                self.car.place = (0.0, 121.0, 0.0)                    # 29 cm from the centre: 10 inside the keep-out
            if not self.window.approach.active:
                break
        self.run_for(0.2)
        self.assertEqual(self.car.calls[-1], ("start_drive", -10.0, 50, 3))
        self.assertEqual(self.returns(), [])

    def test_balls_in_the_goal_area_are_not_seen(self):
        self.app.tracker.x, self.app.tracker.y = 0.0, 0.0
        self.app.goal = Goal(0.0, 35.0, 20.0)                         # where the ball in BOX is
        self.steady()
        self.assertIsNone(self.window.tracker.ball())
        self.app.goal = Goal(0.0, 150.0, 20.0)
        self.steady()
        self.assertIsNotNone(self.window.tracker.ball())

    def test_arrived_too_close_it_backs_out_before_it_releases(self):
        self.goal_collect()
        self.run_until_picked()
        self.run_for(0.2)
        x, y, heading = release_pose((-20.0, 60.0, 75.0), self.app.goal, CarDims())
        fx, fy = forward(heading)
        self.car.place = (x + 3 * fx, y + 3 * fy, heading)            # the drive ran 3 cm past the place
        self.car.busy = False
        self.run_for(0.3)
        self.assertEqual(self.car.calls[-1], ("start_drive", -3.0, 50, 3))
        self.run_for(2.0)
        self.assertNotIn("servo", self.car.kinds()[self.car.calls.index(("start_drive", -3.0, 50, 3)):])
        self.assertTrue(self.window.active)
        self.car.place = (x, y, heading)
        self.car.busy = False
        self.app.tof_mm, self.app.tof_stamp = 60, self.now + 10.0     # the ball is still in the jaws
        for _ in range(40):
            self.run_for(0.1)
            if self.car.calls[-1][:2] == ("start_drive", -6.0):
                break
        self.car.busy = False
        self.run_for(0.2)
        self.assertEqual(self.window.status_var.get(), "Done: released in the goal area")

    # ---- an uncalibrated camera ----
    def warning(self):
        self.run_for(0.1)
        return self.window.warn_var.get()

    def test_an_uncalibrated_real_camera_is_warned_about_with_a_goal_area(self):
        self.assertEqual(self.warning(), "")                          # release at the start, no goal placed
        self.window.release_to_var.set("goal")
        self.assertIn("not calibrated", self.warning())
        self.window.release_to_var.set("start")
        self.app.goal = Goal(0.0, 150.0, 20.0)                        # balls in it are judged by distance all the same
        self.assertIn("not calibrated", self.warning())
        self.app.distance_model = dashboard.DistanceModel.fit([(20, 300), (40, 250), (80, 225)])
        self.assertEqual(self.warning(), "")

    def test_the_pretend_camera_needs_no_calibration(self):
        self.app.sim = object()
        self.app.goal = Goal(0.0, 150.0, 20.0)
        self.window.release_to_var.set("goal")
        self.assertEqual(self.warning(), "")

    def test_the_warning_is_written_to_the_log(self):
        self.goal_collect()
        self.assertTrue(self.window.collect(self.now))
        self.assertIn("not calibrated", self.log_path.read_text(encoding="utf-8"))

    # ---- a ball beside the goal area ----
    def blocked_once(self):
        """A ball beside the circle: the hop towards it would take the car in."""
        self.goal_collect(goal=Goal(30.0, 90.0, 20.0), keep=True)
        self.pose(0.0, 63.0)                                          # 2 cm of room ahead
        self.assertTrue(self.window.collect(self.now))
        first = self.window.approach
        self.approach_until_it_stops(first)
        return first

    def test_a_blocked_approach_drives_to_the_other_side_of_the_ball(self):
        first = self.blocked_once()
        self.assertNotIn("start_drive", self.car.kinds())             # the hop was never made
        ((_, x, y, _heading),) = self.returns()
        ball = (0.0, 63.0 + 18.0 + 7.7 / (340 / 480 - 0.25))
        self.assertAlmostEqual(math.dist((x, y), ball), 35.0, delta=0.1)
        self.assertGreater(math.dist((x, y), (30.0, 90.0)), math.dist(ball, (30.0, 90.0)))
        self.assertTrue(self.window.active)
        self.assertIn("other side", self.window.status_var.get())
        self.car.busy = False
        self.pose(0.0, 63.0)
        self.run_for(0.2)
        self.assertIsNot(self.window.approach, first)
        self.assertTrue(self.window.approach.active)

    def test_blocked_again_the_ball_is_left_and_the_search_goes_on(self):
        self.blocked_once()
        self.car.busy = False
        self.run_for(0.2)
        second = self.window.approach
        self.approach_until_it_stops(second)
        self.assertEqual(len(self.returns()), 1)                      # not round again
        self.run_for(0.2)
        self.assertTrue(self.window.active)
        self.reading(40.0)
        for _ in range(14):                                           # the ball is still in the picture, and left alone now
            self.run_search_step(boxes=(BOX,))
            if not self.window.active:
                break
        self.assertEqual(self.window.status_var.get(), "Stopped: no more balls, 1 left beside the goal")

    def test_stop_ends_the_drive_round(self):
        self.blocked_once()
        self.window.stop()
        self.assertFalse(self.window.active)
        self.assertEqual(self.car.calls[-1], ("stop",))
        self.run_for(1.0)
        self.assertFalse(self.window.active)

    # ---- one ball after another ----
    def delivered_one(self, keep=True):
        """One ball picked and released into the goal area."""
        self.goal_collect(keep=keep)
        self.run_until_picked()
        self.run_for(0.2)
        self.car.busy = False
        first = self.window.approach
        for _ in range(60):                                           # the sensor goes on reporting, as on the car
            self.car.busy = False                                     # every drive ends at once
            self.reading(None)
            self.run_for(0.1)
            if self.window.approach is not first or not self.window.active:
                break
        return first

    def test_keeping_on_it_looks_for_the_next_ball(self):
        first = self.delivered_one()
        self.assertIsNot(self.window.approach, first)
        self.assertTrue(self.window.active)
        for _ in range(14):
            self.run_search_step()
            if not self.window.active:
                break
        self.assertEqual(self.window.status_var.get(), "Done: 1 ball delivered")
        self.assertIn("Done: 1 ball delivered", self.log_path.read_text(encoding="utf-8"))

    def test_released_at_the_start_it_stops_after_one_ball_even_if_auto_is_chosen(self):
        # the ball just released lies right in front of the car: it would be picked up again, and again
        self.ready_to_collect()
        self.window.mode_var.set("auto")
        self.run_until_picked()
        self.run_for(0.2)
        self.car.busy = False
        first = self.window.approach
        for _ in range(60):
            self.reading(None)
            self.run_for(0.1)
        self.assertIs(self.window.approach, first)
        self.assertFalse(self.window.active)
        self.assertIn("released", self.window.status_var.get())

    def test_how_many_and_coming_back_can_only_be_chosen_for_the_goal_area(self):
        def states():
            self.run_for(0.1)
            return {str(w.cget("state")) for w in (self.window.auto_button, self.window.count_button, self.window.count_box,
                                                   self.window.home_box)}

        self.assertEqual(states(), {"disabled"})                                      # release at the start
        self.window.release_to_var.set("goal")
        self.assertEqual(states(), {"normal"})
        self.window.bring_var.set(False)
        self.assertEqual(states(), {"disabled"})

    def test_not_keeping_on_one_ball_is_all(self):
        self.delivered_one(keep=False)
        self.assertFalse(self.window.active)


class WorkAreaCollectTest(GoalBase):
    """Collect with a work area: x -200..200, y -30..570 with the car at (0, 0)."""

    def area(self, **kw):
        self.app.work_area = WorkArea(**kw)

    def test_an_area_too_small_to_turn_in_is_refused(self):
        self.ready_to_collect()
        self.area(width=40.0)
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("too small", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])

    def test_a_goal_area_not_wholly_inside_is_refused(self):
        self.goal_collect(goal=Goal(195.0, 150.0, 20.0))
        self.area()
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("inside the work area", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])

    def test_a_goal_area_with_no_room_to_release_beside_it_is_refused(self):
        self.goal_collect(goal=Goal(0.0, 45.0, 40.0))
        self.area(width=100.0, length=150.0)
        self.assertFalse(self.window.collect(self.now))
        self.assertIn("too close", self.window.status_var.get())

    def test_balls_outside_the_area_are_not_seen(self):
        self.pose(0.0, 0.0)
        self.area(length=80.0)                                        # ends at y 50: the ball in BOX is at 34.8
        self.steady()
        self.assertIsNotNone(self.window.tracker.ball())
        self.area(length=60.0)                                        # ends at y 30
        self.window.tracker.reset()
        self.steady()
        self.assertIsNone(self.window.tracker.ball())

    def test_a_ball_the_car_cannot_reach_inside_the_area_is_left_and_the_run_goes_on(self):
        self.ready_to_collect()
        self.area()
        self.pose(175.0, 100.0, -45.0)                                # by the right edge, facing it: 2 cm of room ahead
        self.assertTrue(self.window.collect(self.now))
        first = self.window.approach
        for _ in range(40):
            self.now += 0.1
            self.reading(40.0)
            self.feed(boxes=((300, 326, 340, 366),))                  # a ball inside the area, just ahead
            if self.window.approach is not first:
                break
        self.assertIsNot(self.window.approach, first)
        self.assertTrue(self.window.active)
        self.assertEqual(len(self.window.world.skipped), 1)
        self.assertNotIn("start_drive", self.car.kinds())

    def test_starting_past_the_margin_it_drives_back_in_before_it_turns(self):                    # pending test 1
        self.ready_to_collect()
        self.area()
        self.pose(190.0, 100.0, 0.0)                                  # driven by hand past the margin: x 175 is the most
        self.assertTrue(self.window.collect(self.now))
        for _ in range(50):
            self.now += 0.1
            self.reading(None)
            self.feed(boxes=())
        moves = [c for c in self.car.calls if c[0] in ("start_return", "start_turn", "start_drive")]
        self.assertEqual(moves[0][0], "start_return", moves)
        self.assertLessEqual(moves[0][1], 176.5)                       # (the nearest the turning point may be)
        self.assertTrue(self.window.active)

    def test_a_ball_that_cannot_be_reached_is_not_said_to_be_beside_the_goal(self):               # pending test 6
        self.ready_to_collect()
        self.area()
        self.pose(175.0, 100.0, -45.0)                                # by the right edge, facing it: 2 cm of room ahead
        self.assertTrue(self.window.collect(self.now))
        first = self.window.approach
        for _ in range(40):
            self.now += 0.1
            self.reading(40.0)
            self.feed(boxes=((300, 326, 340, 366),))
            if self.window.approach is not first:
                break
        self.assertEqual(self.window._left_text(), ", 1 could not be reached")
        self.window._no_more_balls()
        self.assertIn("1 could not be reached", self.window._final)
        self.assertNotIn("goal", self.window._final)

    def test_a_ball_left_beside_the_goal_area_is_said_to_be(self):
        self.goal_collect(goal=Goal(0.0, 100.0, 20.0))
        self.assertTrue(self.window.collect(self.now))
        self.window.world.skipped.append((10.0, 140.0))
        self.assertEqual(self.window._left_text(), ", 1 left beside the goal")

    def test_the_release_place_is_chosen_inside_the_area(self):
        self.goal_collect(goal=Goal(175.0, 150.0, 20.0))
        self.area()
        self.assertTrue(self.window.collect(self.now))
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if self.window.approach._state == "verifying":
                self.car.place = (200.0, 110.0, 0.0)                  # its side of the goal area leaves the work area
            if not self.window.approach.active:
                break
        self.run_for(0.2)
        ((_, x, y, _h, *_stage),) = self.returns()
        self.assertTrue(self.app.work_area.contains((x, y), inset(CarDims())), (x, y))


class ObstacleCollectTest(GoalBase):
    """Collect when something is in the way."""

    def block_every_return(self):
        travel = self.window.travel

        def start_return(*to):
            self.car.start_return(*to)
            travel._travel, travel.blocked = True, True
            travel._end(False, "no way round the obstacle")
            return True

        travel.start_return = start_return

    def test_a_goal_area_that_cannot_be_reached_from_one_side_is_tried_from_others_and_the_ball_is_kept(self):
        self.goal_collect()
        self.assertTrue(self.window.collect(self.now))
        self.block_every_return()
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        for _ in range(40):
            self.reading(None)
            self.run_for(0.1)
        places = {tuple(round(v) for v in c[1:3]) for c in self.returns()}
        self.assertEqual((len(self.returns()), len(places)), (3, 3))
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Stopped: no way to the goal area, the ball is still held")
        self.assertNotIn("releasing", self.log_path.read_text(encoding="utf-8"))

    def blocked_approach(self):
        approach = self.window.approach
        approach.abort("something is closer than the ball")
        self.window._after_approach(self.now)
        return approach

    def test_something_nearer_than_the_ball_gets_a_red_line_and_the_car_looks_again(self):
        self.app.tracker.obstacles = []
        self.goal_collect()
        self.pose(0.0, 0.0)
        self.assertTrue(self.window.collect(self.now))
        self.reading(30.0)
        first = self.blocked_approach()
        ((x, y, heading),) = self.app.tracker.obstacles
        self.assertAlmostEqual(y, 44.0)                               # 14 to the sensor and 30 beyond
        self.assertIsNot(self.window.approach, first)
        self.assertTrue(self.window.active)

    def test_after_eight_of_them_without_a_delivery_it_gives_up(self):
        self.app.tracker.obstacles = []
        self.goal_collect()
        self.assertTrue(self.window.collect(self.now))
        for _ in range(9):
            self.reading(30.0)
            if self.window.approach.active:
                self.blocked_approach()
        self.assertFalse(self.window.active)
        self.assertEqual(self.window._current_status(), "Stopped: cannot get to the remaining balls")

    def test_stop_during_a_step_round_leaves_nothing_driving(self):
        self.app.tracker.obstacles = []
        self.ready_to_collect()
        self.pose(0.0, 0.0)
        self.assertTrue(self.window.collect(self.now))
        self.app.tracker.obstacles.append([0.0, 60.0, 0.0])
        self.window.travel.marks = self.app.tracker.obstacles
        self.window.approach.abort("something else")
        self.window.travel.start_return(0.0, 150.0, 0.0)
        self.window._to_spot = True
        for _ in range(5):
            self.reading(None)
            self.run_for(0.1)
        self.assertIn("start_turn", self.car.kinds())
        self.window.stop()
        calls = len(self.car.calls)
        for _ in range(30):
            self.reading(None)
            self.run_for(0.1)
        self.assertEqual((self.window.active, len(self.car.calls)), (False, calls))


class SearchSpotTest(GoalBase):
    """With a work area, a full look round that finds nothing leads on to the next search spot."""

    def setUp(self):
        super().setUp()
        self.app.work_area = WorkArea()                               # twelve spots: x -133, 0, 133; y 45, 195, 345, 495
        self.pose(0.0, 0.0)

    def start_looking(self, mode="auto"):
        self.ready_to_collect()
        self.window.mode_var.set(mode)
        self.window.release_to_var.set("goal")
        self.app.goal = Goal(-100.0, 300.0, 20.0)
        self.window.home_var.set(False)
        self.assertTrue(self.window.collect(self.now))

    def look_round(self):
        approach = self.window.approach
        for _ in range(16):
            if not approach.active:
                return
            self.run_search_step()
        self.fail(approach.status)

    def arrive(self, ok=True):
        x, y = self.returns()[-1][1:3]
        self.pose(x, y)
        self.car.busy, self.car.motion_result = False, ok
        self.run_for(0.2)
        self.car.motion_result = True

    def test_after_looking_round_it_drives_to_the_nearest_spot_not_yet_seen(self):
        self.start_looking()
        self.look_round()
        self.assertEqual(len(self.returns()), 1)
        _, x, y, heading = self.returns()[0]
        self.assertAlmostEqual(abs(x), 400 / 3, delta=0.5)            # beside it: the spot under its nose was just seen
        self.assertAlmostEqual(y, 45.0, delta=0.5)
        self.assertAlmostEqual(heading, heading_to((0, 0), (x, y)))
        self.assertTrue(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Driving to search spot 1 of 11")

    def test_the_first_drive_counts_the_spots_it_drives_to_not_the_one_it_looked_round_from(self):    # pending test 7
        self.start_looking()
        self.look_round()
        self.assertEqual(self.window.status_var.get(), "Driving to search spot 1 of 11")
        self.arrive()
        self.look_round()
        self.assertEqual(self.window.status_var.get(), "Driving to search spot 2 of 11")

    def test_there_it_looks_round_again(self):
        self.start_looking()
        self.look_round()
        first = self.window.approach
        self.arrive()
        self.assertIsNot(self.window.approach, first)
        self.assertTrue(self.window.approach.active)

    def test_every_spot_is_visited_once_and_then_there_are_no_more_balls(self):
        self.start_looking()
        places = []
        for _ in range(20):
            self.look_round()
            if not self.window.active:
                break
            places.append(tuple(round(v) for v in self.returns()[-1][1:3]))
            self.arrive()
        self.assertEqual(len(places), 11)
        self.assertEqual(len(set(places)), 11)
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Stopped: no more balls")

    def test_a_spot_that_cannot_be_reached_is_not_tried_again(self):
        self.start_looking()
        self.look_round()
        lost = self.returns()[-1][1:3]
        first = self.window.approach
        self.car.busy, self.car.motion_result = False, False          # stopped on the way
        self.run_for(0.2)
        self.car.motion_result = True
        self.assertIsNot(self.window.approach, first)                 # it looks round from where it stopped
        self.look_round()
        self.assertNotEqual(self.returns()[-1][1:3], lost)

    def test_after_a_delivery_the_spots_count_anew(self):
        self.start_looking()
        self.look_round()
        self.arrive()
        self.assertTrue(self.window._visited)
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        self.assertIs(self.window.approach.ok, True, self.window.approach.status)
        delivery = self.window.delivery
        for _ in range(80):
            self.car.busy = False
            self.reading(None)
            self.run_for(0.1)
            if not delivery.active:
                break
        self.assertEqual(self.window._visited, set())

    def test_stop_ends_the_drive_to_a_spot(self):
        self.start_looking()
        self.look_round()
        self.window.stop()
        self.assertFalse(self.window.active)
        self.assertEqual(self.car.calls[-1], ("stop",))
        self.run_for(1.0)
        self.assertFalse(self.window.active)
        self.assertEqual(len(self.returns()), 1)

    def test_one_ball_asked_for_ends_the_run_without_further_spots(self):
        self.start_looking("count")
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        delivery = self.window.delivery
        for _ in range(80):
            self.car.busy = False
            self.reading(None)
            self.run_for(0.1)
            if not delivery.active:
                break
        self.run_for(1.0)
        self.assertFalse(self.window.active)
        self.assertEqual(len(self.returns()), 1)                      # only the way to the goal area


class HowManyAndComingBackTest(GoalBase):
    """Auto (until no ball is found) or a number of balls; and coming back to the start when the run is done."""

    def start_run(self, mode="count", count="1", home=False):
        self.goal_collect()
        self.window.mode_var.set(mode)
        self.window.count_var.set(count)
        self.window.home_var.set(home)
        self.run_until_picked()                                       # Collect was pressed at (5, 7, 30)
        self.run_for(0.2)

    def finish_delivery(self):
        delivery = self.window.delivery
        for _ in range(80):
            self.car.busy = False                                     # every drive ends at once
            self.reading(None)
            self.run_for(0.1)
            if self.window.delivery is not delivery or not delivery.active:
                break

    def pick_again(self):
        for _ in range(100):
            self.now += 0.1
            self.reading(16.0)
            judging = self.window.approach._state in ("picking", "verifying")
            self.feed(boxes=() if judging else (BOX,))
            if not self.window.approach.active:
                break
        self.assertIs(self.window.approach.ok, True, self.window.approach.status)
        self.run_for(0.2)

    def search_until_done(self):
        for _ in range(14):
            if self.window.approach.active:
                self.run_search_step()

    def homeward(self):
        return [c for c in self.returns() if c == ("start_return", 5.0, 7.0, 30.0)]

    def test_it_stops_after_the_number_of_balls_asked_for(self):
        self.start_run(count="2")
        self.finish_delivery()
        self.assertTrue(self.window.active)                           # one more to go
        self.pick_again()
        last = self.window.approach
        self.finish_delivery()
        self.run_for(1.0)
        self.assertFalse(self.window.active)
        self.assertIs(self.window.approach, last)                     # no third approach
        self.assertEqual(self.window.status_var.get(), "Done: 2 balls delivered")

    def test_an_error_after_a_delivery_still_says_how_many(self):                                  # pending test 11
        self.start_run(mode="auto")
        self.finish_delivery()
        self.assertTrue(self.window.active)
        self.window.approach._started -= 1000.0                        # (it ends by the time limit, in its own tick)
        self.run_for(0.3)
        self.assertFalse(self.window.active)
        self.assertIn("took too long", self.window.status_var.get())
        self.assertIn("1 ball delivered", self.window.status_var.get())

    def test_the_place_a_ball_was_released_at_is_left_alone_afterwards(self):                      # pending test 13
        self.start_run(mode="auto")
        place = self.window.delivery.home
        self.finish_delivery()
        fx, fy = forward(place[2])
        claw = (place[0] + fx * CarDims().claw, place[1] + fy * CarDims().claw)
        self.assertTrue(any(math.dist(claw, left) < 5.0 for left in self.window.world.released), self.window.world.released)
        self.assertEqual(self.window.world.skipped, [])                # it is not one of the balls that were left

    def test_one_ball_asked_for_ends_as_before(self):
        self.start_run(count="1")
        self.finish_delivery()
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Done: released in the goal area")
        self.assertEqual(self.homeward(), [])

    def test_fewer_balls_than_asked_for_is_said(self):
        self.start_run(count="3")
        self.finish_delivery()
        self.search_until_done()
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Done: 1 of 3 balls delivered, no more balls")

    def test_a_number_that_makes_no_sense_is_refused(self):
        self.goal_collect()
        for typed in ("", "abc", "0", "-2", "1.5", "1000"):
            self.window.count_var.set(typed)
            self.assertFalse(self.window.collect(self.now), typed)
            self.assertIn("how many", self.window.status_var.get())
        self.assertEqual(self.car.calls, [])
        self.window.mode_var.set("auto")                              # the number does not matter then
        self.assertTrue(self.window.collect(self.now))

    def test_after_the_last_ball_asked_for_it_comes_back_to_the_start(self):
        self.start_run(count="1", home=True)
        self.finish_delivery()
        self.assertTrue(self.window.active)
        self.assertEqual(len(self.homeward()), 1)
        self.assertEqual(self.window.status_var.get(), "Coming back to the start")
        self.run_for(1.0)
        self.assertTrue(self.window.active)                           # still on the way
        self.car.busy = False
        self.run_for(0.2)
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(), "Done: released in the goal area, back at the start")
        self.assertIn("back at the start", self.log_path.read_text(encoding="utf-8"))

    def test_with_no_more_balls_it_comes_back_too(self):
        self.start_run(mode="auto", home=True)
        self.finish_delivery()
        self.assertEqual(self.homeward(), [])                         # not while it is still looking
        self.search_until_done()
        self.assertEqual(len(self.homeward()), 1)
        self.car.busy = False
        self.run_for(0.2)
        self.assertEqual(self.window.status_var.get(), "Done: 1 ball delivered, back at the start")

    def test_finding_nothing_at_all_it_comes_back(self):
        self.goal_collect(keep=True)
        self.window.home_var.set(True)
        self.assertTrue(self.window.collect(self.now))
        self.search_until_done()
        self.car.busy = False
        self.run_for(0.2)
        self.assertEqual(self.window.status_var.get(), "Stopped: no more balls, back at the start")

    def test_a_way_back_that_fails_is_said(self):
        self.start_run(home=True)
        self.finish_delivery()
        self.car.busy, self.car.motion_result, self.car.why = False, False, "turn timed out"
        self.run_for(0.2)
        self.assertFalse(self.window.active)
        self.assertEqual(self.window.status_var.get(),
                         "Done: released in the goal area, but could not get back to the start (turn timed out)")

    def test_stop_ends_the_way_home(self):
        self.start_run(home=True)
        self.finish_delivery()
        self.window.stop()
        self.assertFalse(self.window.active)
        self.assertEqual(self.car.calls[-1], ("stop",))
        self.assertIn("stopped by you", self.window.status_var.get())
        self.run_for(1.0)
        self.assertFalse(self.window.active)

    def test_a_run_you_stop_does_not_come_back(self):
        self.start_run(home=True)
        self.window.stop()
        self.run_for(1.0)
        self.assertEqual(self.homeward(), [])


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
