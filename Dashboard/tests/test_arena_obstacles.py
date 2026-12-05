"""Finding obstacles by comparing a top view with the empty floor, on drawn pictures."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.arena_obstacles import find_obstacles  # noqa: E402


def floor(joint_shift=0, glare_at=(100, 100), level=200):
    """A 180x300 cm floor at 3 px/cm with tile joints and one light reflection."""
    image = np.full((900, 540, 3), level, np.uint8)
    for x in range(180, 540, 180):
        cv2.line(image, (x + joint_shift, 0), (x + joint_shift, 899), (150, 150, 150), 2)
    x, y = glare_at
    cv2.rectangle(image, (x, y), (x + 60, y + 60), (250, 250, 250), -1)
    return image


class Obstacles(unittest.TestCase):
    def test_a_box_is_found_where_it_is_in_cm(self):
        view = floor()
        cv2.rectangle(view, (150, 600), (269, 689), (30, 30, 30), -1)      # 40 x 30 cm
        [box] = find_obstacles(floor(), view)
        np.testing.assert_allclose(box.centre_cm, (70, 85), atol=2)        # y counts from the near edge
        np.testing.assert_allclose(box.size_cm, (40, 30), atol=3)

    def test_moved_joints_glare_and_exposure_are_not_obstacles(self):
        view = floor(joint_shift=4, glare_at=(130, 120), level=185)
        self.assertEqual(find_obstacles(floor(), view), [])

    def test_a_white_box_with_a_crisp_outline_is_found(self):
        view = floor(level=130)          # a floor as dark as the real one, next to white
        cv2.rectangle(view, (300, 500), (389, 559), (255, 255, 255), -1)
        self.assertEqual(len(find_obstacles(floor(level=130), view)), 1)

    def test_a_dark_thing_on_a_former_reflection_is_found(self):
        view = floor(glare_at=(400, 700))
        cv2.rectangle(view, (100, 100), (160, 160), (30, 30, 30), -1)
        self.assertEqual(len(find_obstacles(floor(), view)), 1)

    def test_the_tape_at_the_edges_is_left_out(self):
        view = floor()
        cv2.rectangle(view, (0, 0), (40, 6), (20, 20, 20), -1)
        self.assertEqual(find_obstacles(floor(), view), [])


if __name__ == "__main__":
    unittest.main()
