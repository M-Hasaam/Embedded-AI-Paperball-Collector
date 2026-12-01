import math
import subprocess
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.car_dims import load_dims  # noqa: E402
from helpers.goal_area import Goal  # noqa: E402
from helpers.grab_spot import GrabSpot, load_spot, save_spot  # noqa: E402
from helpers.sim_camera import SimCamera, SimDetector  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401

DASHBOARD_DIR = Path(__file__).resolve().parents[1]


def never(*args, **kwargs):
    raise AssertionError("the simulation must not open the real camera")


class SimulationModeTest(DashboardTest):
    def setUp(self):
        self.build("--sim", CameraWorker=never, DetectorWorker=never)

    def test_nothing_real_is_opened(self):
        self.assertFalse(hasattr(self.app, "ble_thread"))
        self.assertIsNone(self.app.loop)
        self.assertTrue(self.app.connected.is_set())
        self.assertIsInstance(self.app.camera, SimCamera)
        self.assertIsInstance(self.app.detector, SimDetector)
        self.assertTrue(self.app.detector.enabled)

    def test_commands_go_to_the_pretend_car_and_never_to_bluetooth(self):
        with mock.patch.object(dashboard.asyncio, "run_coroutine_threadsafe") as bluetooth:
            self.app._send("M20 50 3")
            self.step(3.0)
        bluetooth.assert_not_called()
        self.assertAlmostEqual(self.app.sim.y, 20.0, delta=1.0)

    def test_a_drive_runs_through_the_dashboard_as_on_the_car(self):
        self.step(0.5)
        self.assertTrue(self.app.drive_encoder(20, 50))
        self.step(0.2)
        self.assertTrue(self.app.drive_busy())
        self.step(3.0)
        self.assertFalse(self.app.drive_busy())
        self.assertFalse(self.app.drive_failed, self.app.drive_fail_reason)
        self.assertAlmostEqual(self.app.tracker.y, self.app.sim.y, delta=0.2)
        self.assertAlmostEqual(self.app.tracker.y, 20.0, delta=1.0)

    def test_a_turn_runs_through_the_path_runner(self):
        self.step(0.5)
        self.assertTrue(self.app.turn_by(90))
        self.step(5.0)
        self.assertFalse(self.app.runner.active, self.app.runner.status)
        self.assertAlmostEqual(self.app.tracker.heading, 90.0, delta=2.0)
        self.assertAlmostEqual(self.app.tracker.heading, self.app.sim.h, delta=0.2)

    def test_a_path_on_the_map_is_driven(self):
        self.step(0.5)
        self.app.path_run_plan([(-40.0, 60.0)])
        self.assertTrue(self.step_until(lambda: not self.app.runner.active, 30.0))
        self.assertAlmostEqual(self.app.sim.x, -40.0, delta=4.0)
        self.assertAlmostEqual(self.app.sim.y, 60.0, delta=4.0)

    def test_the_sensors_and_the_camera_reach_the_screen(self):
        self.app.sim.balls = [[0.0, 74.0]]
        self.step(0.5)
        self.assertAlmostEqual(self.app.dist_cm, 60.0)
        self.assertEqual(len(self.app.detector.latest_frame().detections), 1)
        self.assertIsNotNone(self.app.photo)

    def test_the_window_says_it_is_a_simulation_and_offers_only_what_works_there(self):
        self.assertTrue(self.win.title().endswith("(simulation)"))
        self.assertEqual(self.app.car_text.get(), "Simulated car")
        self.assertEqual(self.header_buttons(), ["Collect", "Path map"])

    def test_the_path_map_and_collect_open_by_themselves(self):
        self.real_wait(0.6)
        self.assertIsNotNone(self.app.path_window)
        self.assertIsNotNone(self.app.collect_window)

    def test_a_grab_spot_is_ready(self):
        self.assertEqual(load_spot(dashboard.SPOT_FILE), GrabSpot(0.5, 17.0))
        self.assertEqual(self.app.grab_spot, GrabSpot(0.5, 17.0))

    def test_the_pretend_arm_starts_where_the_sliders_are(self):
        self.assertEqual([self.app.sim.servos[i] for i in range(4)], [int(s.get()) for s in self.app.servo_scales])


class KeepingTheSimulationsOwnSettingsTest(DashboardTest):
    def test_a_grab_spot_taught_in_the_simulation_is_kept(self):
        self.build("--sim", prepare=lambda files: save_spot(files["SPOT_FILE"], GrabSpot(0.4, 19.0)))
        self.assertEqual(self.app.grab_spot, GrabSpot(0.4, 19.0))


class RunSimulationButtonTest(DashboardTest):
    def setUp(self):
        class NoCamera:
            def __init__(self, *a):
                self.connected, self.message, self.fps = False, "off", 0.0

            def start(self):
                pass

        self.build("--no-ble", CameraWorker=NoCamera, DetectorWorker=NoCamera)

    def test_the_real_dashboard_has_the_button(self):
        self.assertIsNone(self.app.sim)
        self.assertEqual(self.header_buttons(), ["Collect", "Moves", "Pulse chart", "Path map", "Run simulation"])

    def test_pressing_it_twice_opens_one_simulation(self):
        with mock.patch.object(dashboard.subprocess, "Popen") as popen:
            popen.return_value.poll.return_value = None
            self.app.run_simulation()
            self.app.run_simulation()
            self.assertEqual(popen.call_count, 1)
            command = popen.call_args.args[0]
            self.assertEqual(command, [sys.executable, str(DASHBOARD_DIR / "dashboard.py"), "--sim"])
            self.assertIn("already open", self.app.run_status_var.get())
            popen.return_value.poll.return_value = 0                       # it was closed
            self.app.run_simulation()
            self.assertEqual(popen.call_count, 2)

    def test_a_simulation_that_cannot_start_says_why(self):
        with mock.patch.object(dashboard.subprocess, "Popen", side_effect=OSError("no python")):
            self.app.run_simulation()
        self.assertIn("no python", self.app.run_status_var.get())


class SimulationMapTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.app.open_path_window()
        self.map = self.app.path_window
        self.step(0.5)
        self.draw()

    def draw(self):
        self.win.update()
        self.map.refresh(force=True)

    def click(self, x, y):
        """A click on the map at the place (x, y) in cm."""
        cx, cy, scale, w, h = self.map.tf
        self.map._click(types.SimpleNamespace(x=w / 2 + (x - cx) * scale, y=h / 2 - (y - cy) * scale))
        self.draw()

    def items(self, tag):
        return self.map.canvas.find_withtag(tag)

    def test_a_click_adds_a_ball_and_a_click_on_it_takes_it_away(self):
        self.assertEqual(self.map.click_mode, "ball")
        self.click(30.0, 40.0)
        ((x, y),) = self.app.sim.balls
        self.assertAlmostEqual(x, 30.0, delta=0.5)
        self.assertAlmostEqual(y, 40.0, delta=0.5)
        self.assertEqual(len(self.items("ball")), 1)
        self.click(31.0, 41.0)
        self.assertEqual(self.app.sim.balls, [])
        self.assertEqual(self.items("ball"), ())

    def test_the_goal_area_is_placed_with_the_radius_given(self):
        self.assertEqual(self.items("goal"), ())
        self.map.radius_var.set("25")
        self.map.goal_button.invoke()
        self.assertEqual(self.map.click_mode, "goal")
        self.click(-30.0, 50.0)
        goal = self.app.goal
        self.assertAlmostEqual(goal.x, -30.0, delta=0.5)
        self.assertAlmostEqual(goal.y, 50.0, delta=0.5)
        self.assertEqual(goal.radius, 25.0)
        self.assertIs(self.app.sim.goal, goal)
        self.assertEqual(self.map.click_mode, "ball")
        self.assertTrue(self.items("goal"))
        self.map.radius_var.set("30")
        self.map.apply_radius()
        self.assertEqual((self.app.goal.x, self.app.goal.radius), (goal.x, 30.0))
        self.map.remove_goal_button.invoke()
        self.draw()
        self.assertIsNone(self.app.goal)
        self.assertEqual(self.items("goal"), ())

    def test_a_radius_that_makes_no_sense_is_put_right(self):
        for typed, kept in (("", 20.0), ("abc", 20.0), ("1", 8.0), ("900", 100.0), ("24,5", 24.5)):
            self.map.radius_var.set(typed)
            self.assertEqual(self.map.radius(), kept, typed)

    def test_planning_a_path_is_still_there(self):
        self.map.ball_button.invoke()
        self.assertEqual(self.map.click_mode, "path")
        self.click(30.0, 40.0)
        self.assertEqual(len(self.map.waypoints), 1)
        self.assertEqual(self.app.sim.balls, [])
        self.map.ball_button.invoke()
        self.assertEqual(self.map.click_mode, "ball")

    def test_random_balls_clear_and_the_camera_view(self):
        self.map.random_button.invoke()
        self.draw()
        self.assertEqual(len(self.items("ball")), 5)
        self.assertTrue(self.items("view"))
        self.map.clear_balls_button.invoke()
        self.draw()
        self.assertEqual((self.app.sim.balls, self.items("ball")), ([], ()))

    def test_where_the_camera_thinks_the_ball_is(self):
        self.app.sim.balls = [[5.0, 70.0]]
        self.step(0.5)
        self.draw()
        self.assertTrue(self.items("seen"))
        ((x, y),) = self.app.balls_seen(self.now)
        self.assertLess(math.dist((x, y), (5.0, 70.0)), 5.0)

    def test_the_claw_is_drawn_when_the_arm_is_reached_down(self):
        self.assertEqual(self.items("claw"), ())
        self.app.send_servo_command(2, 150, 600)
        self.step(0.5)
        self.draw()
        self.assertTrue(self.items("claw"))

    def test_the_cars_dimensions_can_be_changed(self):
        self.assertIn("2 cm inside", self.map.lands_var.get())
        self.map.dim_vars["claw"].set("26")
        self.map.apply_dims()
        self.assertEqual((self.app.dims.claw, self.app.sim.dims.claw), (26.0, 26.0))
        self.assertEqual(load_dims(dashboard.DIMS_FILE).claw, 26.0)
        self.assertIn("7 cm inside", self.map.lands_var.get())
        self.assertEqual(self.app.grab_spot.ultrasonic_cm, 22.0)              # the pretend pick still reaches the ball
        self.map.dim_vars["claw"].set("15")
        self.map.apply_dims()
        self.assertIn("4 cm outside", self.map.lands_var.get())

    def test_a_dimension_that_makes_no_sense_is_not_taken(self):
        for typed in ("", "far", "-3", "0", "5000"):
            self.map.dim_vars["claw"].set(typed)
            self.map.apply_dims()
            self.assertEqual((self.app.dims.claw, self.map.dim_vars["claw"].get()), (21.0, "21"), typed)

    def test_the_car_is_drawn_to_those_dimensions(self):
        def width_cm():
            xs = self.map.canvas.coords(self.items("car")[0])[0::2]
            return (max(xs) - min(xs)) / self.map.tf[2]

        self.assertAlmostEqual(width_cm(), 16.0, delta=0.2)
        self.map.dim_vars["width"].set("24")
        self.map.apply_dims()
        self.draw()
        self.assertAlmostEqual(width_cm(), 24.0, delta=0.2)

    def test_perfect_takes_the_imperfections_away(self):
        self.assertFalse(self.app.sim.perfect)
        self.map.perfect_button.invoke()
        self.assertTrue(self.app.sim.perfect)

    def test_collect_and_stop_from_the_map(self):
        self.app.sim.balls = [[0.0, 80.0]]
        self.app.set_goal(Goal(80.0, 80.0))
        self.map.collect_button.invoke()
        self.assertTrue(self.app.collect_window.active, self.app.collect_window.status_var.get())
        self.map.stop_button.invoke()
        self.assertFalse(self.app.collect_window.active)

    def test_stop_without_a_collect_run_stops_a_path(self):
        self.app.path_run_plan([(0.0, 80.0)])
        self.map.stop_button.invoke()
        self.assertFalse(self.app.runner.active)

    def test_making_here_the_origin_moves_the_world_with_the_map(self):
        self.app.sim.balls = [[0.0, 120.0]]
        self.app.set_goal(Goal(50.0, 60.0))
        self.app.path_run_plan([(-40.0, 40.0)])
        self.assertTrue(self.step_until(lambda: not self.app.runner.active, 30.0))
        sim = self.app.sim
        ball_away = math.dist((sim.x, sim.y), sim.balls[0])
        goal_away = math.dist((sim.x, sim.y), (self.app.goal.x, self.app.goal.y))
        self.app.path_clear()
        self.step(0.5)
        self.assertEqual((sim.x, sim.y, sim.h), (0.0, 0.0, 0.0))
        self.assertAlmostEqual(math.dist((0, 0), sim.balls[0]), ball_away)
        self.assertAlmostEqual(math.dist((0, 0), (self.app.goal.x, self.app.goal.y)), goal_away)
        self.assertIs(sim.goal, self.app.goal)
        self.assertAlmostEqual(self.app.tracker.heading, 0.0, delta=0.2)
        self.assertLess(math.hypot(self.app.tracker.x, self.app.tracker.y), 0.5)


class RealMapTest(DashboardTest):
    def setUp(self):
        class NoCamera:
            def __init__(self, *a):
                self.connected, self.message, self.fps, self.rotate = False, "off", 0.0, None

            def start(self):
                pass

        class NoDetector(NoCamera):
            def latest_frame(self):
                return None

        self.build("--no-ble", CameraWorker=NoCamera, DetectorWorker=NoDetector)
        self.app.open_path_window()
        self.map = self.app.path_window
        self.win.update()
        self.map.refresh(force=True)

    def test_the_real_cars_map_has_the_goal_area_but_no_pretend_balls(self):
        self.assertEqual(self.map.click_mode, "path")
        self.assertIsNotNone(self.map.goal_button)
        for name in ("ball_button", "random_button", "perfect_button", "collect_button"):
            self.assertIsNone(getattr(self.map, name), name)
        self.assertEqual(self.map.dim_vars, {})
        self.map.goal_button.invoke()
        self.map._click(types.SimpleNamespace(x=100, y=100))
        self.assertIsNotNone(self.app.goal)
        self.assertEqual((self.map.click_mode, self.map.waypoints), ("path", []))
        self.map.refresh(force=True)
        self.assertTrue(self.map.canvas.find_withtag("goal"))


class DataFolderTest(unittest.TestCase):
    def data_dir(self, *flags):
        code = (f"import sys; sys.argv += {list(flags)!r}; sys.path.insert(0, {str(DASHBOARD_DIR)!r}); "
                "from helpers import paths; print(paths.DATA_DIR.relative_to(paths.DASHBOARD_DIR).as_posix())")
        return subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout.strip()

    def test_the_simulation_keeps_its_files_apart(self):
        self.assertEqual(self.data_dir(), "data")
        self.assertEqual(self.data_dir("--sim"), "data/sim")


if __name__ == "__main__":
    unittest.main()
