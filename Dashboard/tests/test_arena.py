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


TAPES_BGR = {"red": (30, 30, 215), "orange": (30, 140, 240), "yellow": (30, 220, 230), "green": (60, 190, 40),
             "blue": (210, 90, 30), "purple": (170, 40, 140)}


def red_picture(skip=(), colour="red"):
    """The same corners in coloured tape on a floor of black and white tiles: dark tape could not be told from the tiles."""
    image = np.full((1280, 960, 3), 200, np.uint8)
    for row in range(0, 1280, 160):
        for col in range(0, 960, 160):
            if (row + col) // 160 % 2:
                image[row:row + 160, col:col + 160] = 15
    fixed = tape_picture(skip=skip)
    tape = (fixed[:, :, 0] == 20) & (fixed[:, :, 1] == 20)
    image[tape] = TAPES_BGR[colour]
    return image


class RedTapeCorners(unittest.TestCase):
    def test_finds_red_corners_on_a_black_tiled_floor(self):
        np.testing.assert_allclose(arena.find_red_corners(red_picture()), CORNERS, atol=4)

    def test_each_colour_is_found_and_only_its_own(self):
        for colour in arena.COLOURS:
            picture = red_picture(colour=colour)
            np.testing.assert_allclose(arena.find_colour_corners(picture, colour), CORNERS, atol=4, err_msg=colour)
            np.testing.assert_allclose(arena.find_any_corners(picture), CORNERS, atol=4, err_msg=colour)
            for other in arena.COLOURS:
                if other != colour:
                    with self.assertRaises(arena.ArenaNotFound, msg=f"{colour} tape taken as {other}"):
                        arena.find_colour_corners(picture, other)

    def test_a_colour_picked_from_the_tape_is_found(self):
        for colour, bgr in TAPES_BGR.items():
            near = tuple(min(255, c + 12) if c < 200 else c - 12 for c in bgr)          # picked a shade off, as a photo has it
            np.testing.assert_allclose(arena.find_picked_corners(red_picture(colour=colour), near), CORNERS, atol=4,
                                       err_msg=colour)

    def test_a_colour_no_name_covers_is_found_by_picking_it(self):
        teal = (150, 150, 20)                                                           # BGR: hue about 90, between green and blue
        picture = red_picture()
        tape = (picture[:, :, 2] == 215)
        picture[tape] = teal
        np.testing.assert_allclose(arena.find_picked_corners(picture, teal), CORNERS, atol=4)
        for name in arena.COLOURS:
            with self.assertRaises(arena.ArenaNotFound):
                arena.find_colour_corners(picture, name)

    def test_a_picked_black_finds_dark_tape_on_a_light_floor(self):
        np.testing.assert_allclose(arena.find_picked_corners(tape_picture(), (20, 20, 20)), CORNERS, atol=4)

    def test_picking_the_wrong_colour_finds_nothing(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_picked_corners(red_picture(colour="red"), TAPES_BGR["blue"])

    def test_an_unknown_colour_is_an_error(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_colour_corners(red_picture(), "pink")

    def test_dark_tape_is_not_red(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_red_corners(tape_picture())

    def test_a_missing_red_corner_is_an_error(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_red_corners(red_picture(skip=(2,)))

    def test_any_takes_red_or_dark(self):
        np.testing.assert_allclose(arena.find_any_corners(red_picture()), CORNERS, atol=4)
        np.testing.assert_allclose(arena.find_any_corners(tape_picture()), CORNERS, atol=4)

    def test_a_grey_picture_has_no_red(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.find_red_corners(np.full((1280, 960), 100, np.uint8))


class PickedCorners(unittest.TestCase):
    def test_any_order_comes_out_far_left_far_right_near_right_near_left(self):
        order = [2, 0, 3, 1]
        np.testing.assert_allclose(arena.corners_from_points(CORNERS[order]), CORNERS, atol=1e-3)

    def test_a_corner_out_of_place_is_an_error(self):
        bad = CORNERS.copy()
        bad[2] = (400, 700)                           # inside the others: no rectangle
        with self.assertRaises(arena.ArenaNotFound):
            arena.corners_from_points(bad)

    def test_not_4_places_is_an_error(self):
        with self.assertRaises(arena.ArenaNotFound):
            arena.corners_from_points(CORNERS[:3])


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
