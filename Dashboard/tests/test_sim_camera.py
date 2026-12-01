import math
import random
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.ball_approach import BallTracker  # noqa: E402
from helpers.ball_distance import ball_position, rough_ahead_cm  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.goal_area import Goal, forward  # noqa: E402
from helpers.sim_camera import SimCamera, SimDetector, detections  # noqa: E402
from helpers.sim_world import SimWorld  # noqa: E402

D = CarDims()


def seen(world):
    return detections(world, random.Random(1))


def place(world, ahead, left=0.0):
    """A ball `ahead` cm in front of the camera and `left` cm to its left."""
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90)
    reach = D.camera + ahead
    return [world.x + fx * reach + lx * left, world.y + fy * reach + ly * left]


def x_ratio(det):
    return (det.x1 + det.x2) / 2 / 640


class PretendCameraTest(unittest.TestCase):
    def setUp(self):
        self.w = SimWorld(perfect=True)

    def test_a_ball_straight_ahead_is_in_the_middle(self):
        self.w.balls = [place(self.w, 60)]
        (det,) = seen(self.w)
        self.assertAlmostEqual(x_ratio(det), 0.5, delta=0.005)
        self.assertAlmostEqual(det.y2 / 480, 0.25 + 7.7 / 60, delta=0.005)

    def test_left_of_the_view_is_left_in_the_picture(self):
        self.w.balls = [place(self.w, 60, 60 * math.tan(math.radians(20)))]
        (det,) = seen(self.w)
        self.assertLess(x_ratio(det), 0.2)

    def test_what_is_outside_the_view_is_not_seen(self):
        self.w.balls = [place(self.w, 60, 60 * math.tan(math.radians(40))), place(self.w, -60), place(self.w, 160), place(self.w, 3)]
        self.assertEqual(seen(self.w), [])

    def test_the_range_is_a_distance_so_turning_to_a_ball_does_not_lose_it(self):
        self.w.balls = [place(self.w, 140, 60)]                       # 152 cm from the camera, at the side of the view
        self.assertEqual(seen(self.w), [])
        self.w.balls = [place(self.w, 135, 55)]                       # 146 cm: seen from here and straight on alike
        self.assertEqual(len(seen(self.w)), 1)
        self.w.balls = [place(self.w, 146)]
        self.assertEqual(len(seen(self.w)), 1)

    def test_a_ball_too_far_to_be_detected_still_shows_in_the_picture(self):
        for ahead in (250, 600, 2000):
            self.w.balls = [place(self.w, ahead)]
            self.assertEqual(seen(self.w), [], ahead)                          # the model does not make it out ...
            picture = SimCamera(self.w).snapshot()[1]
            bottom = int((0.25 + 7.7 / ahead) * 480)
            self.assertGreater(int(picture[bottom - 3, 320].sum()), 600, ahead)      # ... but there it is

    def test_a_far_ball_outside_the_view_is_still_not_in_the_picture(self):
        plain = SimCamera(self.w).snapshot()[1]
        self.w.balls = [place(self.w, 250, 250), place(self.w, -250)]
        self.assertTrue((SimCamera(self.w).snapshot()[1] == plain).all())

    def test_a_nearer_ball_stands_lower(self):
        self.w.balls = [place(self.w, 100, 10), place(self.w, 40, -10)]
        far, near = sorted(seen(self.w), key=lambda d: d.y2)
        self.assertLess(x_ratio(far), 0.5)
        self.assertGreater(x_ratio(near), 0.5)

    def test_a_held_ball_is_not_seen(self):
        self.w.balls = [[0.0, 21.0]]
        for command in ("V2 150 600", "V0 170 600"):
            self.w.command(command)
        self.w.step(1.0)
        self.assertTrue(self.w.holding)
        self.assertEqual(seen(self.w), [])

    def test_an_imperfect_camera_misses_now_and_then(self):
        w = SimWorld(seed=3)
        w.balls = [place(w, 60)]
        rng = random.Random(3)
        found = sum(len(detections(w, rng)) for _ in range(1000))
        self.assertTrue(900 < found < 990, found)

    def test_the_place_of_a_seen_ball_comes_back_out(self):
        for heading in (0.0, 135.0):
            self.w.h, self.w.x, self.w.y = heading, 12.0, -7.0
            self.w.balls = [place(self.w, 60, 15)]
            (det,) = seen(self.w)
            where = ball_position((12.0, -7.0, heading), x_ratio(det), det.y2 / 480, D)
            self.assertLess(math.dist(where, self.w.balls[0]), 2.0, heading)

    def test_a_measured_distance_replaces_the_rough_one(self):
        self.assertAlmostEqual(rough_ahead_cm(0.25 + 7.7 / 50), 50.0)
        x, y = ball_position((0, 0, 0), 0.5, 0.9, D, distance_cm=50.0)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 68.0)


class GoalInThePictureTest(unittest.TestCase):
    """The goal area is painted on the pretend floor, in the same perspective the balls stand in."""

    def setUp(self):
        self.w = SimWorld(perfect=True)

    def picture(self, goal=None):
        self.w.goal = goal
        return SimCamera(self.w).snapshot()[1]

    def goal(self, ahead, left=0.0, radius=20.0):
        x, y = place(self.w, ahead, left)
        return Goal(x, y, radius)

    @staticmethod
    def row(ahead):
        return int((0.25 + 7.7 / ahead) * 480)

    @staticmethod
    def green(pixel):
        r, g, b = (int(v) for v in pixel)
        return g > r + 25 and g > b + 25

    def test_it_lies_on_the_floor_between_its_near_and_far_edge(self):
        picture = self.picture(self.goal(60))
        self.assertTrue(self.green(picture[self.row(60), 320]))
        self.assertTrue(self.green(picture[self.row(44), 320]))
        self.assertTrue(self.green(picture[self.row(76), 320]))
        self.assertFalse(self.green(picture[self.row(36), 320]))               # nearer than its near edge
        self.assertFalse(self.green(picture[self.row(90), 320]))               # beyond its far edge

    def test_it_is_as_wide_as_its_radius_at_that_distance(self):
        picture = self.picture(self.goal(60))
        focal = 0.5 / math.tan(math.radians(D.fov) / 2)
        edge = 320 + focal * 20 / 60 * 640
        row = self.row(60)
        self.assertTrue(self.green(picture[row, int(edge) - 8]))
        self.assertFalse(self.green(picture[row, int(edge) + 8]))
        self.assertFalse(self.green(picture[row, 640 - int(edge) - 8]))

    def test_it_turns_with_the_car(self):
        self.w.h, self.w.x, self.w.y = 135.0, 12.0, -7.0
        picture = self.picture(self.goal(60, 20, 10))                          # to the left
        self.assertTrue(self.green(picture[self.row(60), int(320 - 0.5 / math.tan(math.radians(27.5)) * 20 / 60 * 640)]))
        self.assertFalse(self.green(picture[self.row(60), 320]))

    def test_without_a_goal_or_with_it_behind_the_floor_is_plain(self):
        plain = self.picture()
        for goal in (self.goal(-80), self.goal(40, 200)):
            self.assertTrue((self.picture(goal) == plain).all())

    def test_one_that_reaches_under_the_camera_fills_the_bottom_of_the_picture(self):
        picture = self.picture(self.goal(15))                                  # from 5 cm behind the camera to 35 ahead
        self.assertTrue(self.green(picture[470, 320]))
        self.assertTrue(self.green(picture[self.row(30), 320]))
        self.assertFalse(self.green(picture[self.row(50), 320]))

    def test_nothing_is_painted_in_the_sky(self):
        picture = self.picture(self.goal(300, 0, 100))
        self.assertTrue((picture[:int(0.25 * 480), :400] == self.picture()[:int(0.25 * 480), :400]).all())

    def test_a_ball_lies_on_top_of_it(self):
        self.w.balls = [place(self.w, 60)]
        picture = self.picture(self.goal(60))
        self.assertGreater(int(picture[self.row(60) - 10, 320].sum()), 600)


class SimWorkersTest(unittest.TestCase):
    def setUp(self):
        self.now = 50.0
        clock = mock.patch("time.monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.w = SimWorld(perfect=True)
        self.w.balls = [place(self.w, 50)]
        self.camera = SimCamera(self.w)
        self.detector = SimDetector(self.w, self.camera)

    def test_nothing_before_detection_is_switched_on(self):
        self.detector.start()
        self.assertIsNone(self.detector.latest_frame())
        self.assertIsNone(self.detector.latest())

    def test_a_result_at_most_every_fifth_of_a_second_with_a_new_number(self):
        self.detector.enabled = True
        first = self.detector.latest_frame()
        self.assertEqual((first.width, first.height, len(first.detections), first.stamp), (640, 480, 1, 50.0))
        self.now += 0.1
        self.assertEqual(self.detector.latest_frame(), first)
        self.now += 0.15
        second = self.detector.latest_frame()
        self.assertGreater(second.frame_id, first.frame_id)
        self.assertEqual(self.detector.latest()[0], second.frame_id)

    def test_the_tracker_finds_the_ball(self):
        self.detector.enabled = True
        tracker = BallTracker()
        for _ in range(4):
            tracker.update(self.detector.latest_frame())
            self.now += 0.25
        self.assertAlmostEqual(tracker.ball().x_ratio, 0.5, delta=0.01)

    def test_the_camera_draws_a_picture_and_the_ball_is_in_it(self):
        number, picture = self.camera.snapshot()
        self.assertEqual(picture.shape, (480, 640, 3))
        self.assertGreater(int(picture[int((0.25 + 7.7 / 50) * 480) - 10, 320].sum()), 600)     # a white ball
        self.assertTrue(self.camera.connected)
        self.now += 0.5
        self.assertGreater(self.camera.snapshot()[0], number)


if __name__ == "__main__":
    unittest.main()
