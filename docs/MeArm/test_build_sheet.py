"""Checks of the MeArm sheet that build_sheet.py writes (run: python -m unittest test_build_sheet)."""
import tempfile
import unittest
from pathlib import Path

import ezdxf
from ezdxf import bbox
from ezdxf import path as ezpath
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

import build_sheet as sheet


def outline(entity):
    return Polygon([(v.x, v.y) for v in ezpath.make_path(entity).flattening(0.01)]).buffer(0)


class SheetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        path, cls.placed, cls.moved = sheet.build(Path(cls.folder.name) / "sheet.dxf")
        cls.msp = list(ezdxf.readfile(path).modelspace())

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def layer(self, name):
        return [e for e in self.msp if e.dxf.layer == name]

    def test_no_digit_is_left_on_a_cut_layer(self):
        for name in ("CUT", "CUT_SMALL_JAWS", "CUT_LONG_JAWS"):
            for e in self.layer(name):
                if e.dxftype() == "LWPOLYLINE":                              # the new parts, with their screw holes
                    continue
                b = bbox.extents([e])
                small = max(b.size.x, b.size.y) < 0.27
                hole = e.dxftype() == "CIRCLE" or (len(getattr(e, "control_points", [])) == 16 and abs(b.size.x - b.size.y) < 0.02)
                self.assertFalse(small and not hole, f"{name}: a {b.size.x:.2f} x {b.size.y:.2f} cm shape that looks like a digit")

    def test_the_numbers_are_on_their_own_layer(self):
        self.assertGreater(len(self.layer("LABELS_ENGRAVE")), 600)
        self.assertGreater(self.moved, 600)

    def test_new_gears_replace_the_old_ones_and_fit_inside_the_frame(self):
        frame = box(*sheet.FRAME)
        for name in ("26", "29", "30"):
            self.assertTrue(frame.contains(self.placed[name][0]), name)

    def test_new_gears_keep_their_distance_from_the_other_parts(self):
        new = [self.placed[n][0] for n in ("26", "29", "30")]
        others = [outline(e) for e in self.layer("CUT") + self.layer("CUT_SMALL_JAWS")
                  if e.dxftype() == "SPLINE" and bbox.extents([e]).size.x > 1.0]      # the outlines of the other parts
        for i, gear in enumerate(new):
            for other in others:
                self.assertGreater(gear.distance(other), 0.1)
            for later in new[i + 1:]:
                self.assertGreater(gear.distance(later), 0.1)

    def test_both_jaw_pairs_are_present(self):
        self.assertEqual(len(self.layer("CUT_LONG_JAWS")), 5)             # two jaws and the holes of each
        self.assertGreaterEqual(len(self.layer("CUT_SMALL_JAWS")), 2)

    def test_the_frame_is_not_cut(self):
        self.assertEqual(len(self.layer("SHEET_FRAME")), 2)


if __name__ == "__main__":
    unittest.main()
