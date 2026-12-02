"""The one fence the car keeps to (the goal area from outside, the work area from inside), and what the dashboard does with it."""
import math
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.fence import CLAMP_SPARE_CM, Fence, fence_of  # noqa: E402
from helpers.goal_area import Goal, crosses, keepout, way_round  # noqa: E402
from helpers.goal_guard import GoalGuardCar  # noqa: E402
from helpers.work_area import WorkArea, inset, load_area_settings  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401
from test_moves import FakeCar  # noqa: E402

D, A = CarDims(), WorkArea()                       # x -200..200, y -30..570


class FenceTest(unittest.TestCase):
    def test_a_drive_stops_at_whichever_limit_is_nearer(self):
        fence = Fence(D, goal=Goal(0.0, 100.0, 20.0), area=A)
        self.assertAlmostEqual(fence.allowed_drive((0, 0, 0), 900), 100 - keepout(fence.goal, D))       # the goal first
        self.assertAlmostEqual(fence.allowed_drive((100, 0, 0), 900), 570 - inset(D))                   # the far edge
        self.assertAlmostEqual(fence.allowed_drive((0, 0, 0), -50), -(30 - inset(D)))

    def test_from_outside_the_margin_a_drive_farther_out_is_refused(self):
        car, blocks = FakeCar(), []
        car.position = lambda: (230.0, 100.0, -90.0)                                        # outside, facing farther out
        guard = GoalGuardCar(car, lambda: Fence(D, area=A), lambda: blocks.append(1))
        self.assertFalse(guard.start_drive(20.0, 50, 3))
        self.assertEqual((car.calls, blocks), ([], [1]))
        self.assertTrue(guard.start_drive(-20.0, 50, 3))                                    # backing in
        self.assertEqual(car.calls, [("start_drive", -20.0, 50, 3)])

    def test_which_balls_are_left_alone(self):
        fence = Fence(D, goal=Goal(0.0, 100.0, 20.0), area=A)
        self.assertTrue(fence.hides((0, 126), (0, 0, 0)))                                   # just outside the goal: taken as in it
        self.assertTrue(fence.hides((250, 100), (0, 0, 0)))                                 # outside the work area
        self.assertFalse(fence.hides((150, 300), (0, 0, 0)))

    def test_places_are_brought_where_the_car_may_stand(self):
        fence = Fence(D, goal=Goal(0.0, 100.0, 20.0), area=A)
        self.assertAlmostEqual(fence.clamp((500, 100))[0], 200 - inset(D))
        self.assertAlmostEqual(math.dist(fence.clamp((0, 110)), (0, 100)), keepout(fence.goal, D) + CLAMP_SPARE_CM)     # a little beyond it
        self.assertEqual(fence.clamp((100, 300)), (100, 300))

    def test_a_place_by_a_goal_against_the_edge_is_never_pulled_back_into_it(self):
        # found by review: moved out of the goal, then pulled back into it by the work area
        fence = Fence(D, goal=Goal(-178.0, 250.0, 20.0), area=A)
        x, y = fence.clamp((-185.0, 240.0))
        self.assertGreaterEqual(math.dist((x, y), (-178, 250)), keepout(fence.goal, D) - 0.5)
        self.assertTrue(A.contains((x, y), inset(D) - 1e-6), (x, y))
        self.assertIsNone(fence.way((0.0, 100.0), (-176.0, 230.0)))                      # an end inside it: no way
        cramped = Fence(D, goal=Goal(0.0, 45.0, 40.0), area=WorkArea(width=100, length=150))
        self.assertIsNone(cramped.clamp((0.0, 45.0)))

    def test_a_goal_by_the_edge_is_gone_round_on_the_side_inside_the_area(self):
        fence = Fence(D, goal=Goal(165.0, 200.0, 20.0), area=A)                             # right beside the right edge
        a, b = (150.0, 50.0), (170.0, 400.0)
        way = fence.way(a, b)
        self.assertTrue(way)
        self.assertTrue(all(x < 165 for x, _y in way), way)
        self.assertTrue(all(A.contains(p, inset(D)) for p in way), way)
        self.assertFalse(any(crosses(p, q, fence.goal, D) for p, q in zip([a, *way], [*way, b])))

    def test_no_way_when_neither_side_stays_inside(self):
        fence = Fence(D, goal=Goal(0.0, 200.0, 40.0), area=WorkArea(width=130))
        self.assertIsNone(fence.way((0.0, 50.0), (0.0, 400.0)))

    def test_without_an_area_the_way_round_is_as_before(self):
        goal = Goal(0.0, 100.0, 20.0)
        self.assertEqual(Fence(D, goal=goal).way((0, 20), (0, 180)), way_round((0, 20), (0, 180), goal, D))
        self.assertEqual(Fence(D, area=A).way((0, 20), (0, 180)), [])

    def test_the_release_place_stays_inside_the_area(self):
        fence = Fence(D, goal=Goal(175.0, 200.0, 20.0), area=A)
        x, y, heading = fence.release_pose((190.0, 190.0, 0.0))                             # coming from the edge's side
        self.assertTrue(A.contains((x, y), inset(D)), (x, y))
        self.assertAlmostEqual(math.dist((x, y), (175, 200)), keepout(fence.goal, D))
        back = (x - 175, y - 200)
        far = math.hypot(*back)
        self.assertTrue(A.contains((x + back[0] / far * 6, y + back[1] / far * 6), inset(D)))      # room to back off
        cramped = Fence(D, goal=Goal(0.0, 45.0, 40.0), area=WorkArea(width=100, length=150))
        self.assertIsNone(cramped.release_pose((0, 0, 0)))

    def test_nothing_to_keep_to_means_no_fence(self):
        app = mock.Mock(goal=None, work_area=None, dims=D)
        self.assertIsNone(fence_of(app))
        app.work_area = A
        self.assertIs(fence_of(app).area, A)


class DashboardAreaTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.app.set_work_area(True, 600.0, 400.0)
        self.started = []

    def record_starts(self):
        patch = mock.patch.object(self.app.runner, "start", lambda steps, label, now, path=False: self.started.append(steps) or True)
        patch.start()
        self.addCleanup(patch.stop)

    def points(self):
        return [(s[1], s[2]) for s in self.started[-1] if s[0] == "goto"]

    def at(self, x, y, heading=0.0):
        t = self.app.tracker
        t.x, t.y, t.yaw, t.yaw_ref = x, y, heading, 0.0

    def test_the_area_is_placed_at_the_cars_pose_and_kept(self):
        self.app.set_work_area(False, 600.0, 400.0)
        self.at(10.0, 20.0, 90.0)
        self.app.set_work_area(True, 500.0, 300.0)
        self.assertEqual(self.app.work_area, WorkArea(10.0, 20.0, 90.0, 500.0, 300.0))
        self.assertEqual(load_area_settings(self.app.work_area_file), (True, 500.0, 300.0))
        self.at(50.0, 60.0, 0.0)
        self.app.set_work_area(True, 450.0, 300.0)                      # only the size changes: it stays where it was put
        self.assertEqual(self.app.work_area, WorkArea(10.0, 20.0, 90.0, 450.0, 300.0))
        self.app.set_work_area(False, 450.0, 300.0)
        self.assertIsNone(self.app.work_area)

    def test_driving_places_are_brought_inside(self):
        self.record_starts()
        self.app.return_to(500.0, 100.0, 0.0)
        self.assertAlmostEqual(self.points()[-1][0], 200 - inset(self.app.dims))
        self.app.path_run_plan([(0.0, 900.0)])
        self.assertAlmostEqual(self.points()[-1][1], 570 - inset(self.app.dims))

    def test_no_short_last_stretch_that_would_start_outside(self):
        self.record_starts()
        self.app.return_to(0.0, 570.0 - inset(self.app.dims), 180.0, 15.0)      # 15 cm farther back is past the far edge
        self.assertEqual(len(self.points()), 1)

    def test_no_way_inside_the_area_does_not_start(self):
        self.app.set_work_area(True, 600.0, 130.0)
        self.app.set_goal(Goal(0.0, 200.0, 40.0))
        self.record_starts()
        self.assertFalse(self.app.return_to(0.0, 400.0, 0.0))
        self.app.path_run_plan([(0.0, 400.0)])
        self.assertEqual(self.started, [])
        self.assertIn("no way inside the work area", self.app.runner.status)

    def test_while_collect_travels_it_stops_20_cm_short_of_an_obstacle(self):
        runner = self.app.runner
        runner.get_pose = lambda: "closed"
        runner.label = "Bring back"
        self.assertEqual(runner._stop_cm(), 20.0)
        runner.label = "Run path"
        self.assertEqual(runner._stop_cm(), self.app.path_settings.stop_closed_cm)

    def test_collects_own_stop_is_not_taken_for_you_touching_the_controls(self):
        # found in a run: a step round that gave up stopped the car, and Collect read that as "stopped by you"
        stops = []
        self.app.collect_window.stop = lambda: stops.append(1)
        self.app.collect_window._returning = True                       # Collect is busy
        dashboard.DashboardCar(self.app).stop()
        self.assertEqual(stops, [])
        self.app._send("S")                                             # you, on the drive pad
        self.assertEqual(stops, [1])

    def test_clear_path_places_the_area_at_the_new_start(self):
        self.app._send("Y90")
        self.step(2.0)
        self.app.path_clear()
        self.step(0.3)
        self.assertEqual(self.app.work_area, WorkArea(0.0, 0.0, 0.0, 600.0, 400.0))


if __name__ == "__main__":
    unittest.main()
