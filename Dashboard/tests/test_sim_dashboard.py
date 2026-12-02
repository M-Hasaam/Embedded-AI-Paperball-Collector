import json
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
from helpers.arena_graph import build_graph, export  # noqa: E402
from helpers.car_dims import load_dims  # noqa: E402
from helpers.goal_area import Goal  # noqa: E402
from helpers.grab_spot import GrabSpot, load_spot, save_spot  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402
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

    def test_the_window_says_it_is_a_simulation(self):
        self.assertTrue(self.win.title().endswith("(simulation)"))
        self.assertEqual(self.app.car_text.get(), "Simulated car")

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

    def right_click(self, x, y):
        """A real right-click on the map at the place (x, y) in cm."""
        cx, cy, scale, w, h = self.map.tf
        self.map.canvas.event_generate("<Button-3>", x=int(round(w / 2 + (x - cx) * scale)), y=int(round(h / 2 - (y - cy) * scale)))
        self.draw()

    def test_a_right_click_on_a_ball_removes_it_whatever_a_click_would_do(self):
        for mode in ("ball", "path", "goal"):
            self.app.sim.balls = [[30.0, 40.0], [34.0, 40.0], [-30.0, 40.0]]
            self.map.waypoints = [(10.0, 10.0)]
            self.map.click_mode = mode
            self.draw()
            self.right_click(34.5, 40.0)
            self.assertEqual(self.app.sim.balls, [[30.0, 40.0], [-30.0, 40.0]], mode)       # the nearest one
            self.assertEqual((self.map.waypoints, self.app.goal, self.map.click_mode), ([(10.0, 10.0)], None, mode))
            self.assertEqual(len(self.items("ball")), 2)

    def test_a_right_click_beside_the_balls_removes_the_last_planned_point_as_before(self):
        self.app.sim.balls = [[30.0, 40.0]]
        self.map.waypoints = [(10.0, 10.0), (20.0, 10.0)]
        self.draw()
        self.right_click(-40.0, 40.0)
        self.assertEqual((self.map.waypoints, self.app.sim.balls), ([(10.0, 10.0)], [[30.0, 40.0]]))

    def real_click(self, x, y):
        """A real click on the map at the place (x, y) in cm."""
        cx, cy, scale, w, h = self.map.tf
        at = dict(x=int(round(w / 2 + (x - cx) * scale)), y=int(round(h / 2 - (y - cy) * scale)))
        self.map.canvas.event_generate("<ButtonPress-1>", **at)
        self.map.canvas.event_generate("<ButtonRelease-1>", **at)
        self.draw()

    def highlighted(self):
        return [b.cget("text") for b in (self.map.ball_button, self.map.plan_button, self.map.goal_button)
                if b.cget("bg") == dashboard.ACCENT]

    def test_plan_path_places_points_to_drive_through(self):
        self.assertEqual(self.highlighted(), ["Add ball"])
        self.map.plan_button.invoke()
        self.assertEqual((self.map.click_mode, self.highlighted()), ("path", ["Plan path"]))
        self.real_click(0.0, 40.0)
        self.real_click(-30.0, 40.0)
        self.assertEqual((len(self.map.waypoints), self.app.sim.balls), (2, []))
        self.map.run_button.invoke()
        self.assertTrue(self.step_until(lambda: not self.app.runner.active, 40.0))
        self.assertAlmostEqual(self.app.sim.x, -30.0, delta=4.0)
        self.assertAlmostEqual(self.app.sim.y, 40.0, delta=4.0)

    def test_pressing_it_again_goes_back_to_adding_balls(self):
        self.map.plan_button.invoke()
        self.map.plan_button.invoke()
        self.assertEqual((self.map.click_mode, self.highlighted()), ("ball", ["Add ball"]))
        self.map.plan_button.invoke()
        self.map.ball_button.invoke()                                      # Add ball takes over from planning
        self.assertEqual((self.map.click_mode, self.highlighted()), ("ball", ["Add ball"]))

    def test_run_with_no_points_starts_planning_and_says_what_to_do(self):
        # as seen: Run pressed with Add ball on, and only "Click waypoints on the map first"
        self.map.run_button.invoke()
        self.step(0.5)
        self.draw()
        self.assertEqual(self.map.click_mode, "path")
        self.assertFalse(self.app.runner.active)
        self.assertEqual(self.map.status_var.get(), "Click the map to place the path points, then press Run path")

    def test_the_hint_says_so(self):
        self.assertIn("right-click removes a ball or obstacle", self.map.hint_label.cget("text").lower())
        self.assertIn("Plan path", self.map.hint_label.cget("text"))

    def test_the_goal_area_is_10_cm_in_radius_unless_changed(self):
        self.assertEqual(self.map.radius_var.get(), "10")
        self.map.goal_button.invoke()
        self.click(-30.0, 50.0)
        self.assertEqual(self.app.goal.radius, 10.0)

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
        for typed, kept in (("", 10.0), ("abc", 10.0), ("1", 8.0), ("900", 100.0), ("24,5", 24.5)):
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

    def test_collect_and_stop_beside_the_map(self):
        self.app.sim.balls = [[0.0, 80.0]]
        self.app.set_goal(Goal(80.0, 80.0))
        collect = self.app.collect_window
        collect.collect_button.invoke()
        self.assertTrue(collect.active, collect.status_var.get())
        collect.stop_button.invoke()
        self.assertFalse(collect.active)

    def test_stop_without_a_collect_run_stops_a_path(self):
        self.app.path_run_plan([(0.0, 80.0)])
        self.app.collect_window.stop_button.invoke()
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


class OneWindowTest(DashboardTest):
    """The simulation is a single window: the map on the left; the camera, the balls and goal area, and Collect on the right."""

    def setUp(self):
        self.build("--sim")
        self.map, self.collect = self.app.path_window, self.app.collect_window
        self.step(0.5)

    def controls(self):
        return {"map": self.map.canvas, "camera": self.app.video, "add ball": self.map.ball_button, "place goal": self.map.goal_button,
                "remove goal": self.map.remove_goal_button, "random": self.map.random_button, "clear": self.map.clear_balls_button,
                "perfect": self.map.perfect_button, "auto": self.collect.auto_button, "number": self.collect.count_box,
                "work area": self.map.area_box, "area width": self.map.area_boxes[1],
                "add obstacle": self.map.obstacle_button, "random obstacles": self.map.random_blocks_button,
                "come back": self.collect.home_box, "collect": self.collect.collect_button,
                "stop": self.collect.stop_button, "log": self.collect.log_box, "settings": self.map.settings_button,
                "plan": self.map.plan_button, "run": self.map.run_button, "clear path": self.map.clear_path_button,
                **{f"{name} reading": self.app.sensor_panel.value_labels[name] for name in ("distance", "gripper", "gyro", "encoders", "speed")}}

    def assert_on_screen(self, widgets, width, height):
        self.win.geometry(f"{width}x{height}+3000+3000")
        self.win.update()
        left, top = self.win.winfo_rootx(), self.win.winfo_rooty()
        for name, widget in widgets.items():
            self.assertTrue(widget.winfo_ismapped(), f"{name} is not shown at {width}x{height}")
            self.assertGreaterEqual(widget.winfo_width(), min(widget.winfo_reqwidth(), 300) - 1, f"{name} squeezed, {width}x{height}")
            self.assertLessEqual(widget.winfo_rootx() - left + widget.winfo_width(), self.win.winfo_width(), f"{name}, {width}")
            self.assertLessEqual(widget.winfo_rooty() - top + widget.winfo_height(), self.win.winfo_height(), f"{name}, {height}")

    def test_no_other_window_opens(self):
        self.real_wait(0.5)
        self.assertEqual([w for w in self.win.winfo_children() if isinstance(w, dashboard.tk.Toplevel)], [])
        for part in (self.map.win, self.collect.win):
            self.assertIs(part.winfo_toplevel(), self.win)
        self.app.open_path_window()                                   # asking again opens nothing either
        self.app.open_collect_window()
        self.assertIs(self.app.path_window, self.map)
        self.assertIs(self.app.collect_window, self.collect)

    def test_everything_needed_fits_in_it(self):
        for width, height in ((1510, 875), (1320, 875), (1130, 740)):
            self.assert_on_screen(self.controls(), width, height)
            self.assertGreater(self.map.canvas.winfo_height(), 300)
            hint = self.map.hint_label
            self.assertGreaterEqual(hint.winfo_width(), hint.winfo_reqwidth(), f"the hint is cut off at {width}x{height}")
            self.assertGreater(self.map.canvas.winfo_width(), self.app.video.winfo_width())      # the map is the main thing

    def test_what_a_simulation_does_not_need_is_not_shown(self):
        self.win.update()
        for name, widget in (("arm slider", self.app.servo_scales[0]), ("distance card", self.app.dist_label),
                             ("calibration", self.collect.samples_box), ("move choice", self.collect.combo)):
            self.assertFalse(widget.winfo_ismapped(), name)

    def test_car_settings_open_and_close_in_the_same_window(self):
        def shown():
            self.win.update()
            return [box.winfo_ismapped() for box in self.map.dim_boxes]

        self.assertEqual(len(self.map.dim_boxes), 8)
        self.assertFalse(any(shown()))
        self.map.settings_button.invoke()
        self.assertTrue(all(shown()))
        self.assert_on_screen({**self.controls(), **{f"dimension {i}": b for i, b in enumerate(self.map.dim_boxes)}}, 1130, 740)
        self.map.settings_button.invoke()
        self.assertFalse(any(shown()))

    def test_one_button_clears_the_planned_points_and_the_driven_path(self):
        def texts(widget):
            for child in widget.winfo_children():
                if isinstance(child, dashboard.tk.Button):
                    yield child.cget("text")
                yield from texts(child)

        self.win.update()
        self.assertEqual([t for t in texts(self.map.win) if "Clear p" in t], ["Clear path"])
        self.app.path_run_plan([(0.0, 40.0)])
        self.assertTrue(self.step_until(lambda: not self.app.runner.active, 30.0))
        self.map.waypoints = [(20.0, 20.0)]
        self.map.clear_path_button.invoke()
        self.step(0.5)
        self.assertEqual(self.map.waypoints, [])
        self.assertEqual(len(self.app.tracker.points), 1)                    # the driven trail is gone
        self.assertLess(abs(self.app.tracker.y), 0.5)
        self.assertEqual((self.app.sim.x, self.app.sim.y), (0.0, 0.0))

    def test_the_first_message_says_what_to_do_here(self):
        self.assertIn("goal area", self.collect.status_var.get())
        self.assertNotIn("Detect paper balls", self.collect.status_var.get())

    def test_the_camera_picture_is_drawn_in_it(self):
        self.win.update()
        self.step(0.5)
        self.assertEqual(str(self.app.video.cget("image")), str(self.app.photo))


class SensorColumnTest(DashboardTest):
    """The column at the right of the simulation's window: what the pretend car's sensors say right now."""

    def setUp(self):
        self.build("--sim")
        self.app.sim.perfect = True
        self.step(0.5)

    def read(self, name):
        self.step(0.3)
        panel = self.app.sensor_panel
        return panel.values[name].get(), panel.details[name].get()

    def test_it_stands_to_the_right_of_the_camera_and_collect(self):
        self.win.update()
        panel, video = self.app.sensor_panel, self.app.video
        self.assertGreaterEqual(panel.winfo_rootx(), video.winfo_rootx() + video.winfo_width())
        self.assertLessEqual(panel.winfo_width(), 230)                          # compact

    def test_distance(self):
        self.assertEqual(self.read("distance")[0], "no echo")
        self.app.sim.balls = [[0.0, 74.0]]
        self.assertEqual(self.read("distance")[0], "60.0 cm")

    def test_with_the_arm_down_the_distance_ahead_comes_from_the_gripper(self):
        self.app.sim.balls = [[0.0, 52.0]]                                      # 30 cm past the gripper sensor
        self.app.send_servo_command(2, 150, 600)
        value, detail = self.read("distance")
        self.assertEqual(value, "2.5 cm")                                       # the ultrasonic sees the arm
        self.assertEqual(detail, "ahead 38.0 cm (gripper)")
        self.assertEqual(self.read("gripper")[0], "300 mm")

    def test_gripper(self):
        self.assertEqual(self.read("gripper"), ("out of range", "empty"))
        self.app.sim.holding = True
        self.assertEqual(self.read("gripper"), ("60 mm", "ball in the jaws"))

    def test_speed_standing(self):
        self.assertEqual(self.read("speed"), ("0.0 cm/s", "0% of full speed\n100% = 30 cm/s (assumed)"))

    def test_speed_in_cm_per_second_and_as_a_share_of_full_speed(self):
        self.app._send("U")
        value, detail = self.read("speed")
        self.assertEqual(value, "30.0 cm/s")
        self.assertEqual(detail.splitlines()[0], "100% of full speed, forward")
        self.app._send("S")
        self.app.drive_encoder(100.0, 50, 3)
        value, detail = self.read("speed")
        self.assertEqual((value, detail.splitlines()[0]), ("15.0 cm/s", "50% of full speed, forward"))

    def test_driving_back_says_so(self):
        self.app._send("D")
        self.assertEqual(self.read("speed")[1].splitlines()[0], "100% of full speed, back")

    def test_the_full_speed_it_goes_by_is_the_calibrated_one(self):
        self.app.tracker.cm_per_s_100 = 24.0
        self.app._send("U")
        value, detail = self.read("speed")
        self.assertEqual(value, "30.0 cm/s")
        self.assertEqual(detail, "125% of full speed, forward\n100% = 24 cm/s (calibrated)")

    def test_without_readings_it_says_so(self):
        self.app.wheel_cm = None
        self.app.sensor_panel.show(self.app, 0.0)
        self.assertEqual((self.app.sensor_panel.values["speed"].get(), self.app.sensor_panel.details["speed"].get()),
                         ("--", "no readings"))

    def test_gyro(self):
        self.assertEqual(self.read("gyro"), ("+0.0\u00b0", "not turning"))
        self.app._send("L")
        value, detail = self.read("gyro")
        self.assertTrue(value.startswith("+") and float(value[:-1]) > 5, value)
        self.assertIn("\u00b0/s left", detail)
        self.app._send("S")
        self.app._send("R")
        self.assertIn("right", self.read("gyro")[1])

    def test_encoders(self):
        self.assertEqual(self.read("encoders"), ("L 0.0\nR 0.0 cm", "stopped"))
        self.app._send("M30 50 3")
        self.step(0.5)
        value, detail = self.read("encoders")
        self.assertIn("cm/s", detail)
        self.step(4.0)
        self.assertEqual(self.read("encoders"), ("L 30.0\nR 30.0 cm", "stopped"))

    def test_the_window_opens_wide_enough_for_the_column_where_the_screen_allows(self):
        self.assertEqual(dashboard.Dashboard.sim_window(1536, 960), "1510x875+13+10")
        self.assertEqual(dashboard.Dashboard.sim_window(1920, 1080), "1510x900+20+10")
        self.assertEqual(dashboard.Dashboard.sim_window(1366, 768), "1350x683+8+10")


class DefaultGoalTest(DashboardTest):
    def test_without_a_file_there_is_no_goal(self):
        self.build("--sim")
        self.assertIsNone(self.app.goal)

    def test_the_shipped_goal_is_there_from_the_start_in_the_app_and_the_simulation(self):
        self.build("--sim", prepare=lambda files: (self.folder / "shipped_goal_area.json").write_text(
            '{"on": true, "x": 0, "y": 500, "radius": 10}', encoding="utf-8"))
        self.assertEqual(self.app.goal, Goal(0.0, 500.0, 10.0))
        self.assertEqual(self.app.sim.goal, Goal(0.0, 500.0, 10.0))

    def test_the_saved_default_wins_over_the_shipped_one(self):
        self.build("--sim", prepare=lambda files: ((self.folder / "shipped_goal_area.json").write_text(
            '{"on": true, "x": 0, "y": 500, "radius": 10}', encoding="utf-8"),
            (self.folder / "goal_area.json").write_text('{"on": true, "x": -50, "y": 300, "radius": 15}', encoding="utf-8")))
        self.assertEqual(self.app.goal, Goal(-50.0, 300.0, 15.0))

    def test_save_as_default_keeps_the_goal_it_is_now_for_the_next_start(self):
        self.build("--sim")
        self.app.set_goal(Goal(80.0, 420.0, 12.0))
        self.app.path_window.default_goal_button.invoke()
        self.assertEqual(json.loads((self.folder / "goal_area.json").read_text(encoding="utf-8")),
                         {"on": True, "x": 80.0, "y": 420.0, "radius": 12.0})
        self.assertIn("Saved", self.app.runner.status)

    def test_saving_with_no_goal_makes_the_next_start_have_none(self):
        self.build("--sim", prepare=lambda files: (self.folder / "goal_area.json").write_text(
            '{"on": true, "x": 0, "y": 500, "radius": 10}', encoding="utf-8"))
        self.app.set_goal(None)
        self.app.path_window.default_goal_button.invoke()
        self.assertEqual(json.loads((self.folder / "goal_area.json").read_text(encoding="utf-8")), {"on": False})

    def test_a_file_that_makes_no_sense_gives_no_goal(self):
        self.build("--sim", prepare=lambda files: (self.folder / "goal_area.json").write_text('{"x": "far"}', encoding="utf-8"))
        self.assertIsNone(self.app.goal)


class WorkAreaOnTheMapTest(DashboardTest):
    def setUp(self):
        self.build("--sim", default_area=True)
        self.map = self.app.path_window
        self.step(0.3)
        self.draw()

    def draw(self):
        self.win.update()
        self.map.refresh(force=True)

    def drawn_cm(self):
        """The drawn area's size on the map: (across, along) in cm."""
        xs = self.map.canvas.coords(self.map.canvas.find_withtag("area")[0])
        scale = self.map.tf[2]
        return (max(xs[0::2]) - min(xs[0::2])) / scale, (max(xs[1::2]) - min(xs[1::2])) / scale

    def type_size(self, length, width):
        self.map.area_length_var.set(length)
        self.map.area_width_var.set(width)
        self.map.apply_area()
        self.draw()

    def test_the_simulation_starts_with_six_by_four_metres(self):
        self.assertEqual(self.app.work_area, WorkArea())
        self.assertTrue(self.map.area_var.get())
        self.assertEqual((self.map.area_length_var.get(), self.map.area_width_var.get()), ("600", "400"))
        across, along = self.drawn_cm()
        self.assertAlmostEqual(across, 400, delta=2)
        self.assertAlmostEqual(along, 600, delta=2)

    def test_unticking_it_takes_the_limit_away_and_ticking_brings_it_back(self):
        self.map.area_box.invoke()
        self.draw()
        self.assertIsNone(self.app.work_area)
        self.assertEqual(self.map.canvas.find_withtag("area"), ())
        self.map.area_box.invoke()
        self.draw()
        self.assertEqual(self.app.work_area, WorkArea())

    def test_ticking_it_places_it_where_the_car_is(self):
        self.map.area_box.invoke()
        self.app._send("M50 100 3")
        self.step(3.0)
        self.map.area_box.invoke()
        self.assertAlmostEqual(self.app.work_area.y, self.app.tracker.y)
        self.assertGreater(self.app.work_area.y, 40)

    def test_a_trail_that_changes_colour_after_a_single_point_is_still_drawn(self):
        # seen in a run: the way out turned into a way back after one point, drawing failed, and the screen stopped updating
        self.app.tracker.points = [(0.0, 0.0, "out"), (0.0, 5.0, "back"), (0.0, 10.0, "out"), (0.0, 15.0, "out")]
        self.draw()
        lines = [item for item in self.map.canvas.find_all() if self.map.canvas.type(item) == "line"
                 and self.map.canvas.itemcget(item, "fill") in (dashboard.ACCENT, dashboard.GOOD)
                 and self.map.canvas.itemcget(item, "width") == "3.0"]
        self.assertTrue(lines)

    def test_the_size_can_be_typed(self):
        self.type_size("300", "200")
        self.assertEqual(self.app.work_area, WorkArea(length=300.0, width=200.0))
        across, along = self.drawn_cm()
        self.assertAlmostEqual(across, 200, delta=2)
        self.assertAlmostEqual(along, 300, delta=2)

    def test_a_size_that_makes_no_sense_is_put_back(self):
        for length, width in (("", "400"), ("far", "400"), ("50", "400"), ("600", "9999"), ("-3", "x")):
            self.type_size(length, width)
            self.assertEqual((self.app.work_area, self.map.area_length_var.get(), self.map.area_width_var.get()),
                             (WorkArea(), "600", "400"), (length, width))

    def test_random_balls_land_inside_it(self):
        self.type_size("250", "200")
        for _ in range(4):
            self.map.clear_balls_button.invoke()
            self.map.random_button.invoke()
            self.assertEqual(len(self.app.sim.balls), 5)
            self.assertTrue(all(self.app.work_area.contains(b) for b in self.app.sim.balls), self.app.sim.balls)

    def test_perfect_stands_beside_the_speed_choices(self):
        self.assertEqual(str(self.map.perfect_button.master), str(self.app.speed_buttons[0].master))
        self.map.perfect_button.invoke()
        self.assertTrue(self.app.sim.perfect)


class ObstaclesOnTheMapTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.map, self.sim = self.app.path_window, self.app.sim
        self.step(0.3)
        self.draw()

    def draw(self):
        self.win.update()
        self.map.refresh(force=True)

    def at(self, x, y):
        cx, cy, scale, w, h = self.map.tf
        return dict(x=int(round(w / 2 + (x - cx) * scale)), y=int(round(h / 2 - (y - cy) * scale)))

    def drag(self, a, b):
        c = self.map.canvas
        c.event_generate("<ButtonPress-1>", **self.at(*a))
        c.event_generate("<B1-Motion>", state=256, **self.at(*b))
        c.event_generate("<ButtonRelease-1>", **self.at(*b))
        self.draw()

    def blocks(self):
        return self.map.canvas.find_withtag("block")

    def test_a_drag_draws_a_rectangle_and_the_view_stays(self):
        self.map.obstacle_button.invoke()
        view = self.map.tf
        self.drag((-30.0, 40.0), (10.0, 60.0))
        ((a, _b, c, _d),) = self.sim.obstacles
        for got, want in ((a, (-30.0, 40.0)), (c, (10.0, 60.0))):
            self.assertAlmostEqual(got[0], want[0], delta=1.0)
            self.assertAlmostEqual(got[1], want[1], delta=1.0)
        self.assertEqual(len(self.blocks()), 1)
        self.assertEqual(self.map.view, None)
        self.assertEqual(self.sim.balls, [])

    def test_a_tiny_drag_makes_none(self):
        self.map.obstacle_button.invoke()
        self.drag((0.0, 40.0), (2.0, 41.0))
        self.assertEqual(self.sim.obstacles, [])

    def test_right_click_removes_it_and_clear_empties(self):
        self.sim.add_obstacle((-20.0, 40.0), (20.0, 60.0))
        self.sim.add_obstacle((40.0, 40.0), (60.0, 60.0))
        self.draw()
        self.map.canvas.event_generate("<Button-3>", **self.at(0.0, 50.0))
        self.assertEqual(len(self.sim.obstacles), 1)
        self.map.clear_balls_button.invoke()
        self.assertEqual(self.sim.obstacles, [])

    def test_random_obstacles(self):
        self.map.random_blocks_button.invoke()
        self.draw()
        self.assertEqual((len(self.sim.obstacles), len(self.blocks())), (3, 3))

    def test_running_into_one_is_said(self):
        self.sim.add_obstacle((-20.0, 25.0), (20.0, 45.0))
        self.app._send("M30 100 3")
        self.step(2.0)
        self.draw()
        self.assertIn("TOUCHED an obstacle", self.map.status_var.get())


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

        self.build("--no-ble", default_area=True, CameraWorker=NoCamera, DetectorWorker=NoDetector)
        self.app.open_path_window()
        self.map = self.app.path_window
        self.win.update()
        self.map.refresh(force=True)

    def test_the_real_cars_map_has_the_work_area_unticked(self):
        self.assertFalse(self.map.area_var.get())
        self.assertIsNone(self.app.work_area)
        self.map.area_box.invoke()
        self.assertIsNotNone(self.app.work_area)

    def test_on_the_real_dashboard_the_map_and_collect_are_still_windows_of_their_own(self):
        self.app.open_collect_window()
        for window in (self.map.win, self.app.collect_window.win):
            self.assertIsInstance(window, dashboard.tk.Toplevel)
        self.assertEqual(self.header_buttons(), ["Collect", "Moves", "Pulse chart", "Path map", "Run simulation"])

    def test_the_real_cars_map_has_the_goal_area_but_no_pretend_balls(self):
        self.assertEqual(self.map.click_mode, "path")
        self.assertIsNotNone(self.map.goal_button)
        for name in ("ball_button", "random_button", "perfect_button", "settings_button", "plan_button", "obstacle_button"):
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


class ArenaGraphSimulationTest(DashboardTest):
    def _write_sample(self):
        wall = [(64.0, 70.0), (105.0, 70.0), (105.0, 120.0), (64.0, 120.0)]
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        path = self.folder / "sample-arena-graph.json"
        path.write_text(json.dumps(export(graph, 180, 300, 30, 5, 8, [wall])), encoding="utf-8")
        return path, graph

    def test_cli_graph_loads_work_area_obstacles_and_draws_graph(self):
        self.build("--sim")
        path, graph = self._write_sample()
        self.app.set_goal(Goal(0.0, 500.0, 10.0))
        self.assertTrue(self.app.load_arena_graph(path))
        self.win.update()
        self.app.path_window.refresh(force=True)
        self.assertEqual((self.app.work_area.width, self.app.work_area.length), (180.0, 300.0))
        self.assertEqual(len(self.app.sim.obstacles), 1)
        self.assertIsNone(self.app.goal)
        self.assertEqual(len(self.app.arena_graph.nodes), len(graph.nodes))
        self.assertTrue(self.app.path_window.canvas.find_withtag("arena_graph"))
        self.assertTrue(self.app.path_window.canvas.find_withtag("block"))
        self.app.path_window.clear_balls_button.invoke()
        self.assertIsNone(self.app.arena_graph)
        self.assertEqual(self.app.path_window.canvas.find_withtag("arena_graph"), ())

    def test_cli_flag_loads_graph_at_startup(self):
        import tempfile
        wall = [(64.0, 70.0), (105.0, 70.0), (105.0, 120.0), (64.0, 120.0)]
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "startup-graph.json"
            path.write_text(json.dumps(export(graph, 180, 300, 30, 5, 8, [wall])), encoding="utf-8")
            self.build("--sim", "--graph", str(path))
            self.assertEqual((self.app.work_area.width, self.app.work_area.length), (180.0, 300.0))
            self.assertEqual(len(self.app.sim.obstacles), 1)
            self.assertIsNotNone(self.app.arena_graph)

    def test_collect_uses_mst_search_and_astar_to_goal(self):
        self.build("--sim")
        wall = [(64.0, 70.0), (105.0, 70.0), (105.0, 120.0), (64.0, 120.0)]
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        path = self.folder / "mst-astar.json"
        path.write_text(json.dumps(export(graph, 180, 300, 30, 5, 8, [wall])), encoding="utf-8")
        self.assertTrue(self.app.load_arena_graph(path))
        self.app.set_goal(Goal(20.0, 140.0, 15.0))
        self.app.sim.balls = [[45.0, 45.0]]                        # ball on the MST path (node 14), inside the work area
        self.app.collect_window.mode_var.set("count")
        self.app.collect_window.count_var.set("1")
        self.assertTrue(self.app.collect_window.collect(self.now))
        self.assertTrue(self.app.collect_window._to_mst)
        self.assertTrue(self.app.mst_edges)
        self.assertEqual(self.app.collect_window._mst_walk[0], 0)
        self.assertTrue(self.step_until(lambda: not self.app.collect_window.active, 240.0))
        self.assertEqual(self.app.collect_window.delivered, 1, self.app.collect_window.status_var.get())
        self.assertTrue(self.app.astar_path)
        self.assertFalse(self.app.sim.touched)

    def test_delivery_re_routes_with_alternative_astar_path_when_obstacle_appears(self):
        self.build("--sim")
        graph = build_graph(180, 300, [], spacing=30, clearance=5)
        path = self.folder / "replan-astar.json"
        path.write_text(json.dumps(export(graph, 180, 300, 30, 5, 8, [])), encoding="utf-8")
        self.assertTrue(self.app.load_arena_graph(path))
        self.app.set_goal(Goal(45.0, 180.0, 15.0))
        self.app.sim.balls = [[45.0, 45.0]]
        self.app.collect_window.mode_var.set("count")
        self.app.collect_window.count_var.set("1")
        self.assertTrue(self.app.collect_window.collect(self.now))
        # Wait until the ball is picked and delivery begins, then place an unexpected obstacle on the straight A* corridor
        self.assertTrue(self.step_until(lambda: self.app.collect_window.delivery is not None, 150.0))
        self.app.sim.add_obstacle((25.0, 95.0), (65.0, 115.0))
        self.assertTrue(self.step_until(lambda: not self.app.collect_window.active, 120.0))
        self.assertEqual(self.app.collect_window.delivered, 1, self.app.collect_window.status_var.get())
        self.assertTrue(self.app.blocked_graph_edges or self.app.tracker.obstacles)
        self.assertIn("alternative A* path", self.app.collect_window.log_path.read_text(encoding="utf-8"))

    def test_obstacle_between_car_and_ball_detours_picks_and_traverses_all_mst_nodes(self):
        self.build("--sim")
        # Small 120 x 180 arena with a central obstacle so the whole MST + detour finishes fast
        wall = [(42.0, 75.0), (78.0, 75.0), (78.0, 105.0), (42.0, 105.0)]
        graph = build_graph(120, 180, [wall], spacing=30, clearance=11)
        path = self.folder / "obstacle-between.json"
        path.write_text(json.dumps(export(graph, 120, 180, 30, 11, 8, [wall])), encoding="utf-8")
        self.assertTrue(self.app.load_arena_graph(path))
        self.app.set_goal(Goal(-30.0, 120.0, 12.0))
        # Ball placed just past the right corner of the obstacle: visible from the bottom-right,
        # but with the obstacle sitting near the straight line from the bottom-left/middle approach.
        self.app.sim.balls = [[25.0, 95.0]]
        self.app.collect_window.mode_var.set("auto")
        self.app.collect_window.home_var.set(False)
        self.assertTrue(self.app.collect_window.collect(self.now))
        self.assertTrue(self.step_until(lambda: not self.app.collect_window.active, 240.0))
        cw = self.app.collect_window
        self.assertEqual(cw.delivered, 1, cw.status_var.get())
        self.assertEqual(len(cw._mst_visited), cw._mst_total)
        self.assertFalse(self.app.sim.touched)


if __name__ == "__main__":
    unittest.main()
