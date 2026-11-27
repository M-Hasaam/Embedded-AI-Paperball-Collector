import sys
import tkinter as tk
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import grid_graph  # noqa: E402
from test_grid_route import named  # noqa: E402

ROOT = None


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


class GraphWindowTest(unittest.TestCase):
    def setUp(self):
        self.top = tk.Toplevel(ROOT)
        self.addCleanup(self.top.destroy)
        self.app = grid_graph.GraphWindow(self.top)
        self.addCleanup(self.app.pause)

    def texts(self, tag):
        canvas = self.app.canvas
        return " ".join(canvas.itemcget(item, "text") for item in canvas.find_withtag(tag) if canvas.type(item) == "text")

    def log(self):
        return self.app.log.get("1.0", "end-1c")

    def centre(self, pair):
        (a, b) = [self.app.point(node) for node in pair]
        return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2

    def test_the_car_starts_bottom_left_and_the_goal_is_top_right(self):
        start, goal = self.app.point(self.app.brain.start), self.app.point(self.app.brain.goal)
        self.assertLess(start[0], goal[0])
        self.assertGreater(start[1], goal[1])                         # lower on the screen
        self.assertTrue(self.app.canvas.find_withtag("car"))

    def test_clicking_near_an_edge_finds_it_and_toggles_the_obstacle(self):
        pair = named("AB")
        self.assertEqual(self.app.edge_at(*self.centre(pair)), pair)
        self.assertIsNone(self.app.edge_at(5, 5))
        self.assertIsNone(self.app.edge_at(*self.app.point((0, 0))))   # on a point: which edge is meant is not clear
        x, y = self.centre(pair)
        self.app.click(x, y)
        self.assertEqual(self.app.obstacles, {pair})
        self.assertTrue(self.app.canvas.find_withtag("obstacle-A-B"))
        self.app.click(x, y)
        self.assertEqual(self.app.obstacles, set())
        self.assertFalse(self.app.canvas.find_withtag("obstacle-A-B"))

    def test_stepping_drives_to_the_goal_and_writes_the_log(self):
        for _ in range(4):
            self.app.step()
        self.assertTrue(self.app.brain.arrived)
        self.assertIn("reached the goal in 4 moves", self.log())
        self.assertIn("reached the goal", self.app.status_var.get())

    def test_the_planned_route_is_drawn(self):
        self.assertEqual(len(self.app.canvas.find_withtag("route")), 4)

    def test_the_penalty_and_the_permanent_obstacle_are_shown_on_the_edge(self):
        for pair in (named("AB"), named("AD")):
            self.app.toggle(pair)
        self.app.step()
        first = next(iter(self.app.brain.suspects))
        tag = "label-" + grid_graph.edge_name(first)
        self.assertIn("-1", self.texts(tag))
        for _ in range(2):
            self.app.step()
        self.assertIn("PERMANENT", self.texts(tag))
        self.assertIn("permanent obstacle understood", self.log())
        self.app.step()
        self.assertTrue(self.app.brain.stuck)
        self.assertIn("no way to the goal", self.app.status_var.get())

    def test_auto_run_waits_longer_before_trying_a_blocked_edge_again(self):
        self.assertEqual(self.app.delay(), grid_graph.STEP_MS)
        for pair in (named("AB"), named("AD")):
            self.app.toggle(pair)
        self.app.step()
        self.app.step()
        self.assertEqual(self.app.delay(), grid_graph.RETRY_MS)       # time to take the obstacle away
        self.assertIn("trying it again", self.app.status_var.get())

    def test_run_and_pause(self):
        self.app.run()
        self.assertTrue(self.app.running)
        self.assertEqual(self.app.run_button.cget("text"), "Pause")
        self.app.run()                                                # the same button pauses
        self.assertFalse(self.app.running)
        self.assertEqual(self.app.run_button.cget("text"), "Run")

    def test_back_to_start_keeps_the_penalties_and_forget_drops_them(self):
        self.app.toggle(named("AD"))
        self.app.step()
        self.app.back_to_start()
        self.assertEqual(self.app.brain.node, self.app.brain.start)
        self.assertEqual(len(self.app.brain.suspects), 1)
        self.app.forget()
        self.assertEqual(self.app.brain.suspects, {})
        self.assertEqual(self.app.obstacles, {named("AD")})           # the obstacle itself is still there
        self.app.clear_obstacles()
        self.assertEqual(self.app.obstacles, set())

    def test_removing_an_obstacle_after_a_dead_end_lets_it_think_again(self):
        for pair in (named("AB"), named("AD")):
            self.app.toggle(pair)
        for _ in range(5):
            self.app.step()
        self.assertTrue(self.app.brain.stuck)
        self.app.clear_obstacles()
        self.app.forget()
        for _ in range(4):
            self.app.step()
        self.assertTrue(self.app.brain.arrived)


if __name__ == "__main__":
    unittest.main()
