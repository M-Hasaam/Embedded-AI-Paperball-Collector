import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.car_dims import CarDims  # noqa: E402
from helpers.fence import Fence  # noqa: E402
from helpers.obstacles import allowed_drive, blocks, segment  # noqa: E402

D = CarDims()
WALL = [[0.0, 100.0, 0.0]]                    # a red line across y = 100, from x -10 to 10, seen driving toward +y


class RedLineTest(unittest.TestCase):
    def test_it_lies_across_the_way_it_was_seen(self):
        (ax, ay), (bx, by) = segment(WALL[0])
        self.assertEqual(sorted([(round(ax), round(ay)), (round(bx), round(by))]), [(-10, 100), (10, 100)])

    def test_a_drive_at_it_is_cut_short_and_away_is_free(self):
        room = 100 - (math.hypot(17, 8) + 1)
        self.assertAlmostEqual(allowed_drive(WALL, (0, 0, 0), 150, D), room, delta=1.0)
        self.assertEqual(allowed_drive(WALL, (0, 80, 0), -30, D), -30)
        self.assertEqual(allowed_drive(WALL, (60, 0, 0), 150, D), 150)                   # well past its end

    def test_what_it_blocks(self):
        self.assertTrue(blocks(WALL, (0, 0), (0, 200), D))
        self.assertFalse(blocks(WALL, (40, 0), (40, 200), D))
        self.assertFalse(blocks(WALL, (0, 0), (0, 70), D))

    def test_the_fence_keeps_to_it_and_hides_balls_behind_it(self):
        fence = Fence(D, marks=WALL)
        self.assertLess(fence.allowed_drive((0, 0, 0), 150), 85)
        self.assertTrue(fence.hides((0, 150), (0, 0, 0)))
        self.assertFalse(fence.hides((0, 150), (80, 150, 90)))                           # from the side it is in plain view


if __name__ == "__main__":
    unittest.main()
