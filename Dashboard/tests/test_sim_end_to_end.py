"""Whole runs of the simulation on the real dashboard: Collect finds the balls with the pretend camera, picks them and releases
them into the goal area, and the car's body is never inside the circle."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from helpers.goal_area import Goal, body_inside, in_goal  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401


class WholeRunTest(DashboardTest):
    def run_collect(self, goal, balls, seconds, perfect=True, count=None, home=False):
        self.build("--sim")
        app, sim = self.app, self.app.sim
        sim.perfect = perfect
        app.set_goal(goal)
        sim.balls = [list(b) for b in balls]
        self.step(0.5)
        app.open_collect_window()
        window = app.collect_window
        if count is not None:
            window.mode_var.set("count")
            window.count_var.set(str(count))
        window.home_var.set(home)
        self.assertTrue(window.collect(), window.status_var.get())
        intrusions = []

        def watch():
            window.tick(self.now)                    # its own loop runs on Tk's clock: ticked here, on the test's
            if body_inside((sim.x, sim.y, sim.h), goal, app.dims):
                intrusions.append((round(sim.x, 1), round(sim.y, 1), round(sim.h)))

        finished = self.step_until(lambda: not window.active, seconds, watch=watch)
        story = "\n".join(line for line in (self.folder / "collect_log.txt").read_text(encoding="utf-8").splitlines()[-40:])
        self.assertTrue(finished, f"still going: {window.status_var.get()}\n{story}")
        self.assertEqual(intrusions[:3], [], story)
        return window.status_var.get(), [in_goal(goal, *ball) for ball in sim.balls], story

    def test_one_ball_in_view_ends_up_in_the_goal_area(self):
        status, inside, story = self.run_collect(Goal(-90.0, 60.0), [(10.0, 90.0)], 150.0)
        self.assertEqual(inside, [True], story)
        self.assertEqual(status, "Done: 1 ball delivered", story)

    def test_two_balls_one_of_them_behind_the_goal_area(self):
        status, inside, story = self.run_collect(Goal(0.0, 100.0), [(40.0, 60.0), (0.0, 185.0)], 400.0)
        self.assertEqual(inside, [True, True], story)
        self.assertEqual(status, "Done: 2 balls delivered", story)

    def test_a_ball_far_beyond_the_cameras_reach_is_found_by_searching_the_area(self):
        self.build("--sim", default_area=True)
        app, sim = self.app, self.app.sim
        sim.perfect = True
        goal = Goal(-120.0, 150.0, 10.0)
        app.set_goal(goal)
        sim.balls = [[60.0, 450.0]]
        self.step(0.5)
        window = app.collect_window
        window.mode_var.set("count")
        window.count_var.set("1")
        window.home_var.set(False)
        self.assertTrue(window.collect(), window.status_var.get())
        faults = []

        def watch():
            pose = (sim.x, sim.y, sim.h)
            if not app.work_area.body_inside(pose, app.dims):
                faults.append(("out of the area", pose))
            if body_inside(pose, goal, app.dims):
                faults.append(("in the goal area", pose))

        finished = self.step_until(lambda: not window.active, 900.0, watch=watch)
        story = chr(10).join((self.folder / "collect_log.txt").read_text(encoding="utf-8").splitlines()[-40:])
        self.assertTrue(finished, f"still going: {window.status_var.get()}{chr(10)}{story}")
        self.assertEqual(faults[:3], [], story)
        self.assertEqual([in_goal(goal, *b) for b in sim.balls], [True], story)
        self.assertIn("driving to a place not searched yet", (self.folder / "collect_log.txt").read_text(encoding="utf-8"))      # (the memory is on)

    def test_two_of_three_balls_and_then_home(self):
        status, inside, story = self.run_collect(Goal(-90.0, 60.0), [(10.0, 90.0), (50.0, 40.0), (-20.0, 150.0)], 400.0,
                                                 perfect=False, count=2, home=True)
        self.assertEqual(sum(inside), 2, story)
        self.assertEqual(status, "Done: 2 balls delivered, back at the start", story)
        sim = self.app.sim
        self.assertLess(math.hypot(sim.x, sim.y), 6.0, story)
        self.assertLess(abs((sim.h + 180.0) % 360.0 - 180.0), 5.0, story)

    def test_an_imperfect_car_and_camera_manage_too(self):
        status, inside, story = self.run_collect(Goal(80.0, 80.0), [(-20.0, 80.0), (30.0, -60.0)], 400.0, perfect=False)
        self.assertEqual(inside, [True, True], story)


if __name__ == "__main__":
    unittest.main()
