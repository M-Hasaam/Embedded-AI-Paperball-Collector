"""The arena web page's Python side, run here on drawn pictures."""
import json
import sys
import unittest
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Web_Pages" / "Web_Demo"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import arena_web  # noqa: E402
from test_arena import CORNERS, red_picture, tape_picture  # noqa: E402


def png(image):
    return cv2.imencode(".png", image)[1].tobytes()


class Analyse(unittest.TestCase):
    def boxed(self):
        full = tape_picture()
        cv2.rectangle(full, (430, 700), (540, 790), (30, 30, 30), -1)
        return arena_web.analyse(png(tape_picture()), png(full))

    def test_a_box_comes_back_listed_and_drawn(self):
        photo, view, listed = self.boxed()
        self.assertEqual(len(json.loads(listed)), 1)
        self.assertTrue(photo.startswith(b"\xff\xd8") and view.startswith(b"\xff\xd8"))

    def test_red_tape_on_a_black_tiled_floor_is_found(self):
        full = red_picture()
        cv2.rectangle(full, (430, 700), (540, 790), (200, 200, 60), -1)
        listed = json.loads(arena_web.analyse(png(red_picture()), png(full))[2])
        self.assertEqual(len(listed), 1)

    def test_a_colour_picked_from_a_photo_is_used(self):
        picture = red_picture()
        listed = json.loads(arena_web.analyse(png(picture), png(picture), 180, 300, None, None, "#d71e1e")[2])
        self.assertEqual(listed, [])
        with self.assertRaisesRegex(ValueError, "Empty floor photo"):
            arena_web.analyse(png(picture), png(picture), 180, 300, None, None, "#1e5ad2")      # blue: this tape is red
        with self.assertRaisesRegex(ValueError, "not a colour"):
            arena_web.analyse(png(picture), png(picture), 180, 300, None, None, "#zzzzzz")

    def test_corners_tapped_by_hand_are_used_when_none_are_found(self):
        blank = png(tape_picture(skip=(0, 1, 2, 3)))
        with self.assertRaisesRegex(ValueError, "Empty floor photo"):
            arena_web.analyse(blank, blank)
        taps = [[x / 960, y / 1280] for x, y in CORNERS[[2, 0, 3, 1]]]       # fractions of the picture, any order
        self.assertEqual(json.loads(arena_web.analyse(blank, blank, 180, 300, taps, taps)[2]), [])

    def test_corners_that_make_no_rectangle_are_refused(self):
        blank = png(tape_picture(skip=(0, 1, 2, 3)))
        taps = [[0.1, 0.1], [0.5, 0.5], [0.5, 0.5], [0.52, 0.5]]
        with self.assertRaisesRegex(ValueError, "Empty floor photo"):
            arena_web.analyse(blank, blank, 180, 300, taps, taps)

    def test_boxes_can_be_made_bigger_and_one_left_out(self):
        first = json.loads(self.boxed()[2])[0]
        _, view, listed = arena_web.adjust([], 10)
        bigger = json.loads(listed)[0]
        self.assertAlmostEqual(bigger["long"], first["long"] + 20, places=3)
        self.assertAlmostEqual(bigger["short"], first["short"] + 20, places=3)
        self.assertAlmostEqual(bigger["x"], first["x"], places=3)             # the same middle
        grown = json.loads(arena_web.graph()[1])
        self.assertTrue(view[:2] == bytes([255, 216]))
        arena_web.adjust([], 0)
        plain = json.loads(arena_web.graph()[1])
        self.assertGreater(grown["left_out"], plain["left_out"])             # a bigger box blocks more of the floor
        _, _, left = arena_web.adjust([first["id"]], 0)
        self.assertEqual(json.loads(left), [])
        self.assertEqual(json.loads(arena_web.graph()[1])["left_out"], 0)

    def test_an_obstacle_can_be_added_by_hand(self):
        found = json.loads(self.boxed()[2])
        _, view, listed = arena_web.add(100, 50, 60, 90)                   # any two opposite corners
        listed = json.loads(listed)
        self.assertEqual(len(listed), len(found) + 1)
        mine = listed[-1]
        self.assertEqual((mine["x"], mine["y"], mine["long"], mine["short"]), (80.0, 70.0, 40.0, 40.0))
        self.assertTrue(view[:2] == bytes([255, 216]))
        self.assertGreater(json.loads(arena_web.graph()[1])["left_out"], 0)
        bigger = json.loads(arena_web.adjust([], 5)[2])[-1]                # made bigger like the others
        self.assertEqual((bigger["long"], bigger["short"]), (50.0, 50.0))
        _, _, kept = arena_web.adjust([mine["id"]], 0)                     # and taken out again
        self.assertEqual(len(json.loads(kept)), len(found))

    def test_an_added_obstacle_turns_with_the_map(self):
        self.boxed()
        arena_web.add(10, 20, 50, 40)
        _, listed, width, _ = arena_web.turn("mirror")
        mine = json.loads(listed)[-1]
        self.assertAlmostEqual(mine["x"], width - 30.0, places=3)
        self.assertAlmostEqual(mine["y"], 30.0, places=3)

    def test_too_small_or_outside_is_refused(self):
        self.boxed()
        with self.assertRaises(ValueError):
            arena_web.add(10, 10, 11, 40)
        with self.assertRaises(ValueError):
            arena_web.add(500, 500, 600, 600)

    def test_a_bad_grow_is_refused(self):
        self.boxed()
        with self.assertRaises(ValueError):
            arena_web.adjust([], -1)

    def test_rotating_and_mirroring_move_the_obstacle_with_the_floor(self):
        first = json.loads(self.boxed()[2])[0]
        _, listed, width, length = arena_web.turn("rotate")
        turned = json.loads(listed)[0]
        self.assertEqual((width, length), (300.0, 180.0))
        self.assertAlmostEqual(turned["x"], first["y"], places=3)
        self.assertAlmostEqual(turned["y"], 180.0 - first["x"], places=3)
        mirrored = json.loads(arena_web.turn("mirror")[1])[0]
        self.assertAlmostEqual(mirrored["x"], 300.0 - turned["x"], places=3)
        self.assertEqual(json.loads(arena_web.graph()[1])["area"], {"width": 300.0, "length": 180.0})

    def test_the_graph_follows_its_settings(self):
        self.boxed()
        picture, usual = arena_web.graph()
        usual = json.loads(usual)
        self.assertTrue(picture.startswith(b"\xff\xd8") and usual["edges"] and usual["left_out"])
        self.assertEqual((usual["format"], len(usual["obstacles"])), ("arena-graph/2", 1))
        self.assertLess(len(json.loads(arena_web.graph(30)[1])["nodes"]), len(usual["nodes"]))
        self.assertLess(len(json.loads(arena_web.graph(directions=4)[1])["edges"]), len(usual["edges"]))
        self.assertLess(len(json.loads(arena_web.graph(car_length_cm=60)[1])["edges"]), len(usual["edges"]))

    def test_no_graph_after_photos_that_failed(self):
        self.boxed()
        with self.assertRaises(ValueError):
            arena_web.analyse(b"nonsense", b"nonsense")
        with self.assertRaisesRegex(ValueError, "find the obstacles first"):
            arena_web.graph()

    def test_the_photo_without_corners_is_named(self):
        with self.assertRaisesRegex(ValueError, "Obstacle photo"):
            arena_web.analyse(png(tape_picture()), png(tape_picture(skip=(1,))))

    def test_a_small_photo_is_enlarged_to_the_detector_size(self):
        small = cv2.resize(tape_picture(), None, fx=0.25, fy=0.25)
        self.assertEqual(max(arena_web._read(png(small), "Photo").shape[:2]), arena_web.LONGEST_PX)

    def test_a_file_that_is_no_picture_is_named(self):
        with self.assertRaisesRegex(ValueError, "Empty floor photo"):
            arena_web.analyse(b"nonsense", png(tape_picture()))


if __name__ == "__main__":
    unittest.main()
