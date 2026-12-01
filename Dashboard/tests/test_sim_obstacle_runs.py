"""Whole runs with obstacles on the real dashboard in simulation: the balls arrive, and at no moment does the car touch an
obstacle, leave the work area or reach into the goal area."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from helpers.goal_area import Goal, body_inside, in_goal  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401


class ObstacleRunTest(DashboardTest):
    def run_collect(self, goal, balls, blocks, seconds=900.0, count=None):
        self.build("--sim", default_area=True)
        app, sim = self.app, self.app.sim
        sim.perfect = True
        app.set_goal(goal)
        sim.balls = [list(b) for b in balls]
        for a, b in blocks:
            sim.add_obstacle(a, b)
        self.step(0.5)
        window = app.collect_window
        if count is not None:
            window.mode_var.set("count")
            window.count_var.set(str(count))
        window.home_var.set(False)
        self.assertTrue(window.collect(), window.status_var.get())
        faults = []

        def watch():
            for name, bad in (("touched an obstacle", sim.touched), ("left the area", sim.left_area),
                              ("in the goal area", body_inside((sim.x, sim.y, sim.h), goal, app.dims))):
                if bad and not faults:
                    faults.append((name, round(sim.x), round(sim.y), round(sim.h), window.status_var.get()))

        finished = self.step_until(lambda: not window.active, seconds, dt=0.05, watch=watch)
        story = chr(10).join((self.folder / "collect_log.txt").read_text(encoding="utf-8").splitlines()[-60:])
        self.assertTrue(finished, f"still going: {window.status_var.get()}{chr(10)}{story}")
        self.assertEqual(faults, [], story)
        return window.status_var.get(), [in_goal(goal, *b) for b in sim.balls], story

    def test_round_a_block_between_the_car_and_the_goal(self):
        status, inside, story = self.run_collect(Goal(0.0, 260.0, 10.0), [(0.0, 70.0)], [((-20.0, 140.0), (20.0, 165.0))],
                                                 count=1)
        self.assertEqual(inside, [True], story)
        self.assertIn("obstacle", story)

    def test_a_ball_behind_a_block_is_found_from_elsewhere(self):
        status, inside, story = self.run_collect(Goal(-130.0, 90.0, 10.0), [(0.0, 260.0)], [((-20.0, 150.0), (20.0, 175.0))],
                                                 count=1)
        self.assertEqual(inside, [True], story)

    def test_a_wall_across_the_whole_area_ends_it_with_the_ball_kept(self):
        status, inside, story = self.run_collect(Goal(0.0, 300.0, 10.0), [(0.0, 70.0)], [((-200.0, 170.0), (200.0, 190.0))],
                                                 count=1)
        self.assertEqual(status, "Stopped: no way to the goal area, the ball is still held", story)
        self.assertTrue(self.app.sim.holding, story)


if __name__ == "__main__":
    unittest.main()
