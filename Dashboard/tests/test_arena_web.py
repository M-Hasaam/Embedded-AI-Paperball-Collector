"""The arena web page's Python side, run here on drawn pictures."""
import json
import sys
import unittest
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Web_Demo"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import arena_web  # noqa: E402
from test_arena import tape_picture  # noqa: E402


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
