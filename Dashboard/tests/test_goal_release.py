"""Keeping the car out of the goal area: the guards around Collect's car and moves, and the dashboard's own drives."""
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.ball_approach import Reading  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.fence import CLAMP_SPARE_CM, Fence  # noqa: E402
from helpers.goal_area import Goal, crosses, keepout  # noqa: E402
from helpers.goal_guard import GoalGuardCar, GoalGuardPlayer  # noqa: E402
from helpers.moves import arm_step, drive_step, forward_cm, new_move, turn_step  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401
from test_ball_approach import FakePlayer  # noqa: E402
from test_moves import FakeCar  # noqa: E402

G, D = Goal(0.0, 100.0, 20.0), CarDims()


def move_of(*steps):
    move = new_move("m")
    move["steps"] = list(steps)
    return move


class ForwardTest(unittest.TestCase):
    def test_how_far_forward_a_move_takes_the_car(self):
        arm = arm_step({1: (120, 30)})
        self.assertEqual(forward_cm(move_of(arm, drive_step(10), arm, drive_step(-10))), 10)
        self.assertEqual(forward_cm(move_of(drive_step(-5), drive_step(12))), 7)
        self.assertEqual(forward_cm(move_of(arm)), 0)

    def test_the_pick_move_in_the_project_drives_ten_cm_forward(self):
        moves = Path(__file__).resolve().parents[1] / "moves"
        self.assertEqual(forward_cm(dashboard.load_move(moves / f"{dashboard.PICK_MOVE}.json")), 10)


class Guards(unittest.TestCase):
    def setUp(self):
        self.pose, self.area, self.blocks = (0.0, 0.0, 0.0), Fence(D, goal=G), []
        self.car = FakeCar()
        self.car.position = lambda: self.pose
        self.player = FakePlayer()

    def guard_car(self):
        return GoalGuardCar(self.car, lambda: self.area, lambda: self.blocks.append(1))

    def guard_player(self):
        return GoalGuardPlayer(self.player, self.car, lambda: self.area, lambda: self.blocks.append(1))

    def test_a_move_that_backs_over_the_edge_is_not_played(self):                                  # pending test 4
        self.area = Fence(D, area=WorkArea(0.0, 0.0, 0.0, 600.0, 400.0))      # its near edge is 30 cm behind the start
        self.pose = (0.0, -2.0, 0.0)                                          # 3 cm inside the margin
        self.assertFalse(self.guard_player().start(move_of(drive_step(-20)), 0.0))
        self.assertEqual(self.player.started, [])
        self.assertEqual(self.blocks, [1])

    def test_a_move_that_backs_with_room_is_played(self):
        self.area = Fence(D, area=WorkArea(0.0, 0.0, 0.0, 600.0, 400.0))
        self.pose = (0.0, 100.0, 0.0)
        self.assertTrue(self.guard_player().start(move_of(drive_step(-20)), 0.0))

    def test_a_drive_after_a_turn_is_judged_the_way_the_car_then_faces(self):                      # pending test 5
        self.pose = (45.0, 100.0, 0.0)                                        # beside the goal area, facing along it
        self.assertFalse(self.guard_player().start(move_of(turn_step(90), drive_step(20)), 0.0))    # left: toward the circle
        self.assertEqual(self.player.started, [])

    def test_a_drive_after_a_turn_away_is_played(self):
        self.pose = (45.0, 100.0, 0.0)
        self.assertTrue(self.guard_player().start(move_of(turn_step(-90), drive_step(20)), 0.0))

    def test_sideways_and_too_close_is_not_called_clear(self):                                     # pending test 9
        self.assertIsNone(dashboard.CollectWindow._way_out((0.0, 65.0, 90.0), G, D))

    def test_sideways_and_just_inside_is_still_clear(self):
        self.assertEqual(dashboard.CollectWindow._way_out((0.0, 61.5, 90.0), G, D), 0.0)

    def test_a_drive_into_the_area_is_cut_short(self):
        self.assertTrue(self.guard_car().start_drive(90.0, 50, 3))
        self.assertEqual(self.car.calls, [("start_drive", 59.5, 50, 3)])      # 61 to the keep-out, less room to run past
        self.assertEqual(self.blocks, [])

    def test_a_fast_drive_is_given_more_room_to_run_past(self):
        self.assertTrue(self.guard_car().start_drive(90.0, 100, 3))           # seen on the car: up to 11 cm past at 100%
        self.assertEqual(self.car.calls, [("start_drive", 50.0, 100, 3)])
        self.assertEqual(self.blocks, [])

    def test_a_fast_drive_with_room_to_run_past_is_left_alone(self):
        self.guard_car().start_drive(50.0, 100, 3)
        self.assertEqual(self.car.calls, [("start_drive", 50.0, 100, 3)])

    def test_with_too_little_room_for_a_fast_drive_it_is_made_slowly(self):
        self.pose = (0.0, 45.0, 0.0)                                          # 16 cm to the keep-out
        self.assertTrue(self.guard_car().start_drive(40.0, 100, 3))
        self.assertEqual(self.car.calls, [("start_drive", 14.5, 50, 3)])
        self.assertEqual(self.blocks, [])

    def test_a_drive_ending_just_short_of_the_keep_out_leaves_room_to_run_past_too(self):
        self.guard_car().start_drive(60.5, 50, 3)                             # seen in a run: 0.5 cm past, then a turn there
        self.assertEqual(self.car.calls, [("start_drive", 59.5, 50, 3)])

    def test_a_pick_move_with_no_room_to_run_past_is_not_played(self):
        self.pose = (0.0, 50.0, 0.0)                                          # 11 cm of room for a 10 cm drive
        self.assertFalse(self.guard_player().start(move_of(drive_step(10)), 0.0))

    def test_a_clear_drive_is_left_alone(self):
        self.guard_car().start_drive(40.0, 50, 3)
        self.assertEqual(self.car.calls, [("start_drive", 40.0, 50, 3)])

    def test_with_next_to_no_room_the_drive_is_refused(self):
        self.pose = (0.0, 59.0, 0.0)                                  # 2 cm of room
        self.assertFalse(self.guard_car().start_drive(10.0, 50, 3))
        self.assertEqual((self.car.calls, self.blocks), ([], [1]))
        self.assertTrue(self.guard_car().start_drive(-10.0, 50, 3))   # backing away is fine

    def test_without_a_goal_nothing_changes(self):
        self.area, self.pose = None, (0.0, 59.0, 0.0)
        self.guard_car().start_drive(10.0, 50, 3)
        self.assertEqual(self.car.calls, [("start_drive", 10.0, 50, 3)])

    def test_the_rest_is_the_car_itself(self):
        guard = self.guard_car()
        guard.start_turn(40.0)
        self.assertTrue(guard.motion_active())
        guard.stop()
        self.assertEqual(self.car.calls, [("start_turn", 40.0), ("stop",)])

    def test_a_pick_move_that_would_reach_into_the_area_is_not_played(self):
        self.pose = (0.0, 57.0, 0.0)                                  # 4 cm outside the keep-out, facing it
        guard = self.guard_player()
        self.assertFalse(guard.start(move_of(drive_step(10)), 0.0))
        self.assertEqual((self.player.started, self.blocks), ([], [1]))
        self.assertEqual((guard.active, guard.ok), (False, False))
        self.assertIn("goal area", guard.status)

    def test_a_pick_move_with_room_is_played(self):
        guard = self.guard_player()
        move = move_of(drive_step(10))
        self.assertTrue(guard.start(move, 0.0))
        self.assertEqual(self.player.started, [move])
        self.assertTrue(guard.active)
        guard.tick(0.1)
        self.assertEqual(self.player.ticks, 1)
        self.player.finish(True)
        self.assertEqual((guard.active, guard.ok), (False, True))

    def test_facing_away_the_same_move_is_played(self):
        self.pose = (0.0, 57.0, 180.0)
        self.assertTrue(self.guard_player().start(move_of(drive_step(10)), 0.0))


class DashboardKeepsOutTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.app.set_goal(Goal(0.0, 100.0, 20.0))
        self.started = []

    def at(self, x, y, heading=0.0):
        t = self.app.tracker
        t.x, t.y, t.yaw, t.yaw_ref = x, y, heading, 0.0

    def record_starts(self):
        patch = mock.patch.object(self.app.runner, "start", lambda steps, label, now, path=False: self.started.append(steps) or True)
        patch.start()
        self.addCleanup(patch.stop)

    def points(self):
        return [(s[1], s[2]) for s in self.started[-1] if s[0] == "goto"]

    def assert_clear(self, *path):
        self.assertFalse(any(crosses(a, b, self.app.goal, self.app.dims) for a, b in zip(path, path[1:])), path)

    def test_the_goal_is_known_to_the_pretend_car_too(self):
        self.assertEqual(self.app.sim.goal, self.app.goal)

    def test_a_way_through_the_area_goes_round_it(self):
        self.record_starts()
        self.assertTrue(self.app.return_to(0.0, 180.0, 0.0))
        self.assertGreater(len(self.points()), 1)
        self.assertEqual(self.points()[-1], (0.0, 180.0))
        self.assert_clear((0.0, 0.0), *self.points())
        self.assertEqual(self.started[-1][-1], ["turn_to", 0.0])

    def test_lined_up_with_nothing_to_go_round_it_drives_straight_to_the_place(self):
        self.app.set_goal(None)
        for x, heading in ((0.0, 0.0), (8.0, -4.0)):                          # dead ahead, and 4 degrees off
            self.app.runner.active = False
            self.record_starts()
            self.assertTrue(self.app.return_to(x, 100.0, heading, 15.0))
            self.assertEqual(self.started[-1], [["goto", x, 100.0], ["turn_to", heading]], heading)

    def test_arriving_at_an_angle_keeps_the_short_last_stretch(self):
        self.app.set_goal(None)
        self.record_starts()
        self.assertTrue(self.app.return_to(60.0, 100.0, 0.0, 15.0))
        self.assertEqual(self.started[-1], [["goto", 60.0, 85.0], ["goto", 60.0, 100.0], ["turn_to", 0.0]])

    def test_the_last_stretch_to_the_release_place_is_short(self):
        self.record_starts()
        self.at(30.0, 0.0)                                                    # coming in at an angle
        self.app.return_to(0.0, 61.0, 0.0, 15.0)
        self.assertEqual(self.points(), [(0.0, 46.0), (0.0, 61.0)])

    def test_close_by_no_staging_point_is_needed(self):
        self.record_starts()
        self.at(0.0, 50.0)
        self.app.return_to(0.0, 61.0, 0.0, 15.0)
        self.assertEqual(self.points(), [(0.0, 61.0)])

    def test_a_planned_path_goes_round_and_never_ends_inside(self):
        self.record_starts()
        self.app.path_run_plan([(0.0, 180.0), (0.0, 105.0)])
        points = self.points()
        self.assert_clear((0.0, 0.0), *points)
        self.assertIn((0.0, 180.0), points)
        last = points[-1]
        self.assertAlmostEqual(((last[0] - 0) ** 2 + (last[1] - 100) ** 2) ** 0.5, keepout(self.app.goal, self.app.dims) + CLAMP_SPARE_CM)

    def test_the_way_back_goes_round_and_keeps_its_corners_straight(self):
        self.at(0.0, 180.0)
        self.app.tracker.corners = [(0.0, 0.0), (0.0, 180.0)]
        self.record_starts()
        self.app.path_return()
        points = self.points()
        self.assert_clear((0.0, 180.0), *points)
        self.assertEqual(points[-1], (0.0, 0.0))
        self.assertEqual(self.app.runner.via, set(points[:-1]))

    def test_passing_a_point_that_only_goes_round_forgets_no_corner(self):
        runner = self.app.runner
        self.app.tracker.corners = [(0.0, 0.0), (0.0, 180.0)]
        runner.label, runner.via, runner.target = "Return", {(49.0, 100.0)}, (49.0, 100.0)
        runner._end_leg(self.now, 0.0)
        self.assertEqual(len(self.app.tracker.corners), 2)
        runner.target = (0.0, 0.0)
        runner._end_leg(self.now, 0.0)
        self.assertEqual(len(self.app.tracker.corners), 1)

    def test_a_corner_moved_out_of_the_goal_area_is_still_forgotten(self):                         # pending test 10
        runner, tracker = self.app.runner, self.app.tracker
        tracker.corners = [(0.0, 0.0), (0.0, 105.0), (0.0, 180.0)]
        self.at(0.0, 180.0)
        self.record_starts()
        self.app.path_return()
        steps = self.started[-1]
        points = [tuple(step[1:3]) for step in steps if step[0] == "goto"]
        corners = [p for p in points if p not in runner.via]                  # the corner (0, 105) is inside the keep-out: moved out
        self.assertNotIn((0.0, 105.0), points)
        moved = corners[0]
        self.assertNotIn(moved, runner.via)
        runner.label, runner.target = "Return", tuple(moved)
        runner._end_leg(self.now, 0.0)
        self.assertEqual(len(tracker.corners), 2)                             # reaching it undoes that corner

    def test_a_point_that_only_leads_round_is_not_a_corner(self):
        runner, tracker = self.app.runner, self.app.tracker
        tracker.corners = [(0.0, 0.0), (0.0, 200.0)]
        self.at(0.0, 200.0)
        self.record_starts()
        self.app.path_return()
        around = [step[1:3] for step in self.started[-1] if step[0] == "goto"]
        self.assertGreater(len(around), 1)                                    # the way back to (0, 0) goes round the goal area
        runner.label, runner.target = "Return", tuple(around[0])
        before = len(tracker.corners)
        runner._end_leg(self.now, 0.0)
        self.assertEqual(len(tracker.corners), before)

    def test_bringing_back_a_ball_in_the_area_is_not_an_obstacle(self):
        self.at(0.0, 45.0)
        self.app.dist_cm, self.app.dist_stamp = 41.0, self.now            # the echo comes from the middle of the circle
        self.app.runner.active, self.app.runner.label = True, "Bring back"
        self.assertIsNone(self.app._runner_distance(self.now))
        self.app.runner.label = "Run path"
        self.assertEqual(self.app._runner_distance(self.now), 41.0)
        self.app.runner.label = "Bring back"
        self.app.dist_cm = 10.0
        self.assertEqual(self.app._runner_distance(self.now), 10.0)

    def test_collect_does_not_hear_the_balls_in_the_area_either(self):
        self.at(0.0, 45.0)
        self.app.dist_cm, self.app.dist_stamp = 41.0, self.now
        world = dashboard.DashboardWorld(self.app, dashboard.BallTracker())
        self.assertEqual(world.reading(), Reading(None, self.now))
        self.app.set_goal(None)
        self.assertEqual(world.reading(), Reading(41.0, self.now))


if __name__ == "__main__":
    unittest.main()
