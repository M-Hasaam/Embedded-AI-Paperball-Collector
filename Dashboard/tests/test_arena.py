"""Finding the marked floor rectangle, on drawn pictures where the true corners are known."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import arena  # noqa: E402

# far left, far right, near right, near left, in a 960x1280 picture
CORNERS = np.float32([[330, 448], [652, 447], [874, 1218], [108, 1208]])


def unit(v):
    return v / np.linalg.norm(v)


def tape_picture(corners=CORNERS, skip=()):
    image = np.full((1280, 960, 3), 200, np.uint8)
    for i, corner in enumerate(corners):
        if i in skip:
            continue
        a, b = corners[(i + 1) % 4], corners[(i - 1) % 4]
        length, thick = (28, 4) if i < 2 else (70, 11)
        u, v = unit(a - corner), unit(b - corner)
        shape = [corner, corner + u * length, corner + u * length + v * thick, corner + (u + v) * thick,
                 corner + v * length + u * thick, corner + v * length]
        cv2.fillPoly(image, [np.round(shape).astype(np.int32)], (20, 20, 20))
    return image


class TapeCorners(unittest.TestCase):
    def check(self, image):
        np.testing.assert_allclose(arena.find_tape_corners(image), CORNERS, atol=4)

    def test_finds_the_4_corners_in_order(self):
        self.check(tape_picture())

    def test_ignores_long_tape_dark_furniture_and_a_stray_l(self):
        image = tape_picture()
        cv2.line(image, (290, 228), (648, 227), (20, 20, 20), 5)          # the room's long tape line
        cv2.line(image, (648, 227), (955, 850), (20, 20, 20), 8)
        cv2.rectangle(image, (0, 300), (200, 700), (30, 30, 30), -1)      # a desk
        cv2.line(image, (500, 800), (560, 800), (20, 20, 20), 10)         # an L that fits no rectangle
        cv2.line(image, (500, 800), (460, 755), (20, 20, 20), 10)
        self.check(image)

    def test_far_tape_that_looks_grey_not_black(self):
        image = tape_picture()
        far = image[:640]
        far[far[:, :, 0] < 100] = 95
        self.check(image)

    def test_a_missing_corner_is_an_error(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_tape_corners(tape_picture(skip=(2,)))


class ArucoCorners(unittest.TestCase):
    def picture(self, ids=arena.MARKER_IDS):
        image = np.full((1280, 960), 200, np.uint8)
        for marker_id, (x, y) in zip(arena.MARKER_IDS, CORNERS.astype(int)):
            if marker_id in ids:
                marker = cv2.resize(arena.marker_image(marker_id), (80, 80), interpolation=cv2.INTER_AREA)
                image[y - 40:y + 40, x - 40:x + 40] = marker
        return image

    def test_finds_the_marker_centres_in_order(self):
        np.testing.assert_allclose(arena.find_aruco_corners(self.picture()), CORNERS, atol=3)

    def test_a_missing_marker_is_named(self):
        with self.assertRaisesRegex(arena.ArenaNotFound, r"\[2\]"):
            arena.find_aruco_corners(self.picture(ids=(0, 1, 3)))


class FloorPlaces(unittest.TestCase):
    def setUp(self):
        self.arena = arena.Arena(CORNERS, 180, 300)

    def test_the_corners_are_the_rectangle(self):
        for pixel, place in zip(CORNERS, [(0, 300), (180, 300), (180, 0), (0, 0)]):
            np.testing.assert_allclose(self.arena.to_floor(pixel), place, atol=1e-3)

    def test_to_picture_undoes_to_floor(self):
        np.testing.assert_allclose(self.arena.to_picture(self.arena.to_floor((500, 700))), (500, 700), atol=1e-3)

    def test_top_view_is_to_scale(self):
        self.assertEqual(self.arena.top_view(tape_picture(), px_per_cm=3).shape, (900, 540, 3))


if __name__ == "__main__":
    unittest.main()
