"""The car's place from markers at known places, on drawn pictures."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import wall_markers as W  # noqa: E402

FOV, WIDTH = 55.0, 640
FOCAL = WIDTH / 2 / math.tan(math.radians(FOV / 2))


def picture(number, ahead, right):
    """The camera's view of one upright marker `ahead` cm in front of it and `right` cm to the side."""
    side = round(FOCAL * W.MARKER_CM / ahead)
    image = np.full((480, WIDTH, 3), 255, np.uint8)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), number, side)
    x = round(WIDTH / 2 + FOCAL * right / ahead - side / 2)
    image[200:200 + side, x:x + side] = marker[..., None]
    return image


class CarPlace(unittest.TestCase):
    def check(self, heading, car, marker):
        ahead_x, ahead_y = -math.sin(math.radians(heading)), math.cos(math.radians(heading))
        camera = (car[0] + 18 * ahead_x, car[1] + 18 * ahead_y)
        dx, dy = marker[0] - camera[0], marker[1] - camera[1]
        ahead, right = dx * ahead_x + dy * ahead_y, dx * ahead_y - dy * ahead_x
        found = W.car_place(W.see(picture(12, ahead + W.TRIM_CM, right)), WIDTH, heading, {12: marker}, FOV, 18.0)
        self.assertIsNotNone(found)
        self.assertLess(math.dist(found[0], car), 3.0, found)

    def test_facing_up(self):
        self.check(0.0, (20.0, 30.0), (35.0, 130.0))

    def test_turned_left(self):
        self.check(90.0, (100.0, 50.0), (10.0, 40.0))

    def test_an_unknown_marker_says_nothing(self):
        self.assertIsNone(W.car_place(W.see(picture(3, 80, 0)), WIDTH, 0.0, {12: (0, 100)}, FOV, 18.0))


class Layout(unittest.TestCase):
    def test_the_usual_layout_is_written_once_and_another_arena_size_is_refused(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "wall_markers.json"
            markers, note = W.load_layout(path, 130, 200)
            self.assertEqual(markers[12], (140, 210))
            self.assertTrue(note)
            self.assertEqual(W.load_layout(path, 130, 200), (markers, ""))
            self.assertEqual(W.load_layout(path, 180, 300)[0], {})


class Fixing(unittest.TestCase):
    def run_for(self, found, here=(0.0, 0.0)):
        fixer, answers = W.Fixer(), []
        for i in range(10):
            answers.append(fixer.update(i * 0.2, True, here, i, lambda: (found, [10])))
        return [a for a in answers if a != (None, None)]

    def test_one_correction_while_still(self):
        answers = self.run_for((10.0, 0.0))
        self.assertEqual([a[0] for a in answers], [(10.0, 0.0)])

    def test_a_wild_one_is_refused_and_a_tiny_one_left(self):
        self.assertIsNone(self.run_for((200.0, 0.0))[0][0])
        self.assertIsNone(self.run_for((1.0, 0.0))[0][0])

    def test_a_path_waits_at_a_node_until_the_look_is_over(self):
        fixer = W.Fixer()
        self.assertTrue(fixer.hold(10.0, "a"))
        self.assertTrue(fixer.hold(11.0, "a"))
        self.assertFalse(fixer.hold(11.3, "a"))                  # no marker read: on it goes
        self.assertTrue(fixer.hold(20.0, "b"))
        for i in range(6):
            fixer.update(20.0 + i * 0.2, True, (0.0, 0.0), i, lambda: ((10.0, 0.0), [10]))
        self.assertFalse(fixer.hold(21.0, "b"))                  # corrected: on it goes

    def test_nothing_while_driving(self):
        self.assertEqual(W.Fixer().update(5.0, False, (0, 0), 1, lambda: self.fail("looked")), (None, None))


if __name__ == "__main__":
    unittest.main()
