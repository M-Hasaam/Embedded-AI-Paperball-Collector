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
    def test_a_box_comes_back_listed_and_drawn(self):
        full = tape_picture()
        cv2.rectangle(full, (430, 700), (540, 790), (30, 30, 30), -1)
        photo, view, listed = arena_web.analyse(png(tape_picture()), png(full))
        self.assertEqual(len(json.loads(listed)), 1)
        self.assertTrue(photo.startswith(b"\xff\xd8") and view.startswith(b"\xff\xd8"))

    def test_the_photo_without_corners_is_named(self):
        with self.assertRaisesRegex(ValueError, "Obstacle photo"):
            arena_web.analyse(png(tape_picture()), png(tape_picture(skip=(1,))))

    def test_a_file_that_is_no_picture_is_named(self):
        with self.assertRaisesRegex(ValueError, "Empty floor photo"):
            arena_web.analyse(b"nonsense", png(tape_picture()))


if __name__ == "__main__":
    unittest.main()
