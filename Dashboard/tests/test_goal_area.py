import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.car_dims import CarDims, load_dims, save_dims  # noqa: E402
from helpers.goal_area import (LEG_SPARE_CM, Goal, allowed_drive, body_inside, crosses, drop_inside_cm, forward, heading_to, in_goal,  # noqa: E402
                               keepout, reading_outside_goal, release_pose, way_round)

G, D = Goal(0.0, 100.0, 20.0), CarDims()                    # poses are (x, y, heading): 0 = +y, + = left


class DirectionTest(unittest.TestCase):
    def test_forward_and_heading_agree_with_the_path_map(self):
        for h, ahead in ((0, (0, 1)), (90, (-1, 0)), (180, (0, -1)), (-90, (1, 0))):
            fx, fy = forward(h)
            self.assertAlmostEqual(fx, ahead[0])
            self.assertAlmostEqual(fy, ahead[1])
            self.assertAlmostEqual(math.cos(math.radians(heading_to((5, 5), (5 + ahead[0], 5 + ahead[1])) - h)), 1.0)


class KeepOutTest(unittest.TestCase):
    def test_the_keep_out_is_the_radius_the_half_length_and_two_cm(self):
        self.assertEqual(keepout(G, D), 39.0)
        wide = CarDims(width=24.0)                                                       # corners reach 20.8 cm
        self.assertGreater(keepout(G, wide) - G.radius, math.hypot(17, 12))

    def test_the_body_inside_the_circle_is_noticed(self):
        self.assertFalse(body_inside((0, 61, 0), G, D))                                  # front at y 78, edge at 80
        self.assertTrue(body_inside((0, 64, 0), G, D))
        self.assertFalse(body_inside((0, 61, 90), G, D))

    def test_a_drive_at_the_circle_stops_at_the_keep_out(self):
        self.assertAlmostEqual(allowed_drive((0, 0, 0), 90.0, G, D), 61.0)
        self.assertAlmostEqual(allowed_drive((0, 0, 0), 40.0, G, D), 40.0)
        self.assertAlmostEqual(allowed_drive((0, 0, 180), -90.0, G, D), -61.0)           # reversing into it

    def test_a_drive_past_it_is_not_clipped(self):
        self.assertAlmostEqual(allowed_drive((60, 0, 0), 200.0, G, D), 200.0)

    def test_from_inside_only_a_drive_away_is_allowed(self):
        self.assertEqual(allowed_drive((0, 70, 0), 5.0, G, D), 0.0)
        self.assertEqual(allowed_drive((0, 70, 0), -20.0, G, D), -20.0)

    def test_backing_off_from_the_release_place_is_allowed(self):
        pose = release_pose((37.0, 20.0, 0.0), G, D)
        self.assertEqual(allowed_drive(pose, -6.0, G, D), -6.0)
        self.assertAlmostEqual(allowed_drive(pose, 6.0, G, D), 0.0, places=6)


class ReleaseTest(unittest.TestCase):
    def test_the_release_place_faces_the_centre_from_the_cars_side(self):
        x, y, h = release_pose((50, 100, 0), G, D)
        self.assertAlmostEqual(math.hypot(x, y - 100), 39.0)
        self.assertAlmostEqual(x, 39.0)
        fx, fy = forward(h)
        self.assertAlmostEqual(fx, -1.0)
        self.assertAlmostEqual(fy, 0.0, places=6)

    def test_a_car_standing_on_the_centre_still_gets_a_place(self):
        x, y, _h = release_pose((0, 100, 0), G, D)
        self.assertAlmostEqual(math.hypot(x, y - 100), 39.0)

    def test_the_claw_reaches_two_cm_inside(self):
        self.assertEqual(drop_inside_cm(D), 2.0)
        self.assertEqual(drop_inside_cm(CarDims(claw=26.0)), 7.0)

    def test_what_counts_as_in_the_goal(self):
        self.assertTrue(in_goal(G, 0, 81))
        self.assertFalse(in_goal(G, 0, 75))
        self.assertTrue(in_goal(G, 0, 75, margin=8))


class WayRoundTest(unittest.TestCase):
    def test_a_way_through_the_circle_goes_round(self):
        for a, b in (((0, 20), (0, 180)), ((0, 61), (0, 139))):                          # the second hugs the keep-out
            self.assertTrue(crosses(a, b, G, D))
            path = [a, *way_round(a, b, G, D), b]
            self.assertFalse(any(crosses(p, q, G, D) for p, q in zip(path, path[1:])), path)

    def test_a_way_that_only_just_misses_the_keep_out_goes_wider(self):
        a, b = (38.7, 0), (38.7, 200)                                                    # the keep-out is 39
        path = [a, *way_round(a, b, G, D), b]
        self.assertGreater(len(path), 2)
        for p, q in zip(path, path[1:]):
            self.assertFalse(crosses(p, q, G, D, spare=LEG_SPARE_CM), path)

    def test_a_clear_way_needs_no_points(self):
        self.assertEqual(way_round((60, 0), (60, 200), G, D), [])

    def test_a_big_circle_is_gone_round_too(self):
        big = Goal(0.0, 300.0, 150.0)
        a, b = (0, 100), (0, 500)
        path = [a, *way_round(a, b, big, D), b]
        self.assertFalse(any(crosses(p, q, big, D) for p, q in zip(path, path[1:])), path)


class ReadingTest(unittest.TestCase):
    def test_a_reading_of_a_ball_inside_the_circle_is_not_an_obstacle(self):
        self.assertIsNone(reading_outside_goal((0, 45, 0), 41.0, G, D))                  # sensor at y 59, hit at y 100
        self.assertEqual(reading_outside_goal((0, 0, 0), 30.0, G, D), 30.0)
        self.assertIsNone(reading_outside_goal((0, 0, 0), None, G, D))


class CarDimsTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.file = Path(self.folder.name) / "car_dims.json"

    def test_the_defaults_are_the_cars(self):
        d = CarDims()
        self.assertEqual((d.length, d.width, d.ultrasonic, d.camera, d.fov, d.camera_range, d.gripper_sensor, d.claw),
                         (34, 16, 14, 18, 55, 150, 22, 21))

    def test_dims_survive_saving_and_a_bad_file_gives_the_defaults(self):
        self.assertEqual(load_dims(self.file), CarDims())
        save_dims(self.file, CarDims(claw=24.0))
        self.assertEqual(load_dims(self.file).claw, 24.0)
        for bad in ("garbage", "[1, 2]", '{"claw": "far"}', '{"claw": -3}'):
            self.file.write_text(bad, encoding="utf-8")
            self.assertEqual(load_dims(self.file), CarDims(), bad)


if __name__ == "__main__":
    unittest.main()
