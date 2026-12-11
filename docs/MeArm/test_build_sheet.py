"""Checks of the two MeArm sheets that build_sheet.py writes (run: python -m unittest test_build_sheet)."""
import tempfile
import unittest
from pathlib import Path

import ezdxf
from ezdxf import bbox
from ezdxf import path as ezpath
from shapely.geometry import Polygon, box

import build_sheet as sheet


def outline(entity):
    return Polygon([(v.x, v.y) for v in ezpath.make_path(entity).flattening(0.01)]).buffer(0)


class SheetTests:
    jaws = None

    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.path, cls.placed, cls.moved = sheet.build(Path(cls.folder.name) / "sheet.dxf", jaws=cls.jaws)
        cls.doc = ezdxf.readfile(cls.path)
        cls.msp = list(cls.doc.modelspace())

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_the_file_holds_cuts_only(self):
        self.assertEqual({e.dxf.layer for e in self.msp}, {"CUT"})
        self.assertNotIn("LABELS_ENGRAVE", [layer.dxf.name for layer in self.doc.layers])
        self.assertGreater(self.moved, 900)                                  # numbers and text that were left out

    def test_no_digit_or_letter_is_left_in_the_file(self):
        for e in self.msp:
            if e.dxftype() == "LWPOLYLINE":                                  # the new parts, with their screw holes
                continue
            b = bbox.extents([e])
            small = max(b.size.x, b.size.y) < 0.27
            hole = e.dxftype() == "CIRCLE" or (len(e.control_points) == 16 and abs(b.size.x - b.size.y) < 0.02)
            self.assertFalse(small and not hole, f"a {b.size.x:.2f} x {b.size.y:.2f} cm shape that looks like a digit")

    def test_the_new_parts_are_inside_the_sheet_and_keep_their_distance(self):
        frame = box(*sheet.FRAME)
        others = [outline(e) for e in self.msp if e.dxftype() == "SPLINE" and bbox.extents([e]).size.x > 1.0]
        names = list(self.placed)
        for i, name in enumerate(names):
            shape = self.placed[name][0]
            self.assertTrue(frame.contains(shape), name)
            for other in others:
                self.assertGreater(shape.distance(other), 0.08, name)
            for later in names[i + 1:]:
                self.assertGreater(shape.distance(self.placed[later][0]), 0.08, f"{name} and {later}")

    def test_the_gears_are_there(self):
        for name in ("26", "29", "30"):
            self.assertIn(name, self.placed)


class SmallJawsSheet(SheetTests, unittest.TestCase):
    jaws = "small"

    def test_only_the_gears_are_new_and_the_small_jaws_stay(self):
        self.assertEqual(sorted(self.placed), ["26", "29", "30"])
        jaws = [e for e in self.msp if e.dxftype() == "SPLINE" and len(e.control_points) in (1432, 1384)]
        self.assertEqual(len(jaws), 2)


class LongJawsSheet(SheetTests, unittest.TestCase):
    jaws = "long"

    def test_the_long_jaws_replace_the_small_ones(self):
        self.assertEqual(sorted(self.placed), ["26", "27", "28", "29", "30"])
        jaws = [e for e in self.msp if e.dxftype() == "SPLINE" and len(e.control_points) in (1432, 1384)]
        self.assertEqual(jaws, [])
        for name in ("27", "28"):
            self.assertGreater(self.placed[name][0].bounds[2] - self.placed[name][0].bounds[0], 5.0)


if __name__ == "__main__":
    unittest.main()
