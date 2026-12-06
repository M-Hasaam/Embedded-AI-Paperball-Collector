import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.car_dims import CarDims  # noqa: E402
from helpers.goal_area import Goal  # noqa: E402
from helpers.work_area import WorkArea, inset, load_area_settings, save_area_settings  # noqa: E402

A, D = WorkArea(), CarDims()                      # 600 long and 400 wide, the car at (0, 0) facing +y


class ShapeTest(unittest.TestCase):
    def test_the_default_area_lies_ahead_of_the_start(self):
        self.assertEqual(sorted(A.corners()), [(-200, -30), (-200, 570), (200, -30), (200, 570)])
        self.assertEqual(A.local((0, 0)), (30, 0))
        self.assertEqual(A.local((50, 100)), (130, 50))                    # along from the near edge, across + = right

    def test_it_turns_with_the_start_pose(self):                           # heading 90: the 600 runs toward -x
        area = WorkArea(10, 20, 90)
        self.assertTrue(area.contains((-500, 20)))
        self.assertFalse(area.contains((100, 20)))

    def test_what_it_contains(self):
        self.assertTrue(A.contains((199, 569)))
        self.assertFalse(A.contains((201, 100)))
        self.assertFalse(A.contains((190, 100), 20))

    def test_the_start_pose_is_inside_with_the_whole_body(self):
        self.assertTrue(A.body_inside((0, 0, 0), D))
        self.assertFalse(A.body_inside((0, -10, 0), D))
        self.assertFalse(A.body_inside((190, 100, 0), D))

    def test_a_turning_point_inside_the_inset_keeps_the_body_inside_whatever_way_it_faces(self):
        self.assertAlmostEqual(inset(D), math.hypot(17, 8) + 5)
        for heading in range(0, 360, 5):
            self.assertTrue(A.body_inside((200 - inset(D) - 0.01, 100, heading), D), heading)

    def test_a_goal_area_must_lie_wholly_inside(self):
        self.assertTrue(A.holds_goal(Goal(185, 100, 10)))
        self.assertFalse(A.holds_goal(Goal(195, 100, 10)))
        self.assertFalse(A.holds_goal(Goal(0, -25, 10)))

    def test_an_area_the_car_cannot_turn_in(self):
        self.assertFalse(A.too_small(D))
        self.assertTrue(WorkArea(width=40).too_small(D))
        self.assertTrue(WorkArea(length=55).too_small(D))


class DriveTest(unittest.TestCase):
    def test_a_drive_is_cut_at_the_margin(self):
        self.assertAlmostEqual(A.allowed_drive((0, 0, 0), -50, D), -(30 - inset(D)))
        self.assertAlmostEqual(A.allowed_drive((0, 0, -90), 500, D), 200 - inset(D))
        self.assertAlmostEqual(A.allowed_drive((0, 100, 45), 900, D), (200 - inset(D)) * math.sqrt(2))
        self.assertEqual(A.allowed_drive((0, 0, 0), 100, D), 100)

    def test_from_outside_only_a_drive_back_in(self):
        self.assertEqual(A.allowed_drive((0, -60, 0), -10, D), 0.0)
        self.assertEqual(A.allowed_drive((0, -60, 0), 40, D), 40)
        self.assertEqual(A.allowed_drive((230, 100, 90), 30, D), 30)       # facing -x: back toward the area
        self.assertEqual(A.allowed_drive((230, 100, -90), 30, D), 0.0)

    def test_along_the_edge_from_just_outside_is_not_farther_out(self):
        self.assertAlmostEqual(A.allowed_drive((190, 100, 0), 40, D), 40.0)

    def test_standing_on_the_margin_it_may_leave_it_but_not_cross_it(self):
        pose = (200 - inset(D), 100, 90)
        self.assertEqual(A.allowed_drive(pose, 20, D), 20)
        self.assertAlmostEqual(A.allowed_drive(pose, -20, D), 0.0)

    def test_a_place_outside_is_brought_in(self):
        x, y = A.clamp((500, 900), D)
        self.assertAlmostEqual(x, 200 - inset(D))
        self.assertAlmostEqual(y, 570 - inset(D))
        self.assertEqual(A.clamp((10, 100), D), (10, 100))


class SearchSpotTest(unittest.TestCase):
    def test_the_search_spots_cover_it(self):
        spots = A.search_spots(D)
        self.assertEqual(len(spots), 12)
        for corner in A.corners():
            self.assertLess(min(math.dist(s, corner) for s in spots), 150)
        self.assertTrue(all(A.contains(s, inset(D) - 1e-6) for s in spots))

    def test_a_small_area_has_one_spot(self):
        self.assertEqual(len(WorkArea(length=140, width=100).search_spots(D)), 1)


class SettingsTest(unittest.TestCase):
    def test_they_survive_saving_and_a_bad_file_counts_as_none(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "work_area.json"
            self.assertIsNone(load_area_settings(path))
            save_area_settings(path, False, 500.0, 300.0)
            self.assertEqual(load_area_settings(path), (False, 500.0, 300.0))
            for bad in ("garbage", "[1]", '{"on": true}', '{"on": true, "length": -1, "width": 3}',
                        '{"on": true, "length": "far", "width": 3}'):
                path.write_text(bad, encoding="utf-8")
                self.assertIsNone(load_area_settings(path), bad)


class NearlyAlongTheEdge(unittest.TestCase):
    def test_a_car_a_little_past_an_edge_can_still_back_up_along_it(self):
        area, dims = WorkArea(), CarDims()
        pose = (area.width / 2.0 - inset(dims) + 3.0, 100.0, 1.3)          # past the right edge's limit, backing a hair outward
        self.assertEqual(area.allowed_drive((pose[0], pose[1], 1.3), -12.0, dims), -12.0)
        self.assertEqual(area.allowed_drive((pose[0], pose[1], 90.0), -12.0, dims), 0.0)      # straight out: still refused


if __name__ == "__main__":
    unittest.main()
