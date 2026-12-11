"""Checks of the 2.5:1 gripper gears: the numbers first, then the parts and their motion as OpenSCAD makes them."""
import math
import re
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gears  # noqa: E402


class GeometryTest(unittest.TestCase):
    def test_the_centres_stay_where_they_are(self):
        pinion, jaw = gears.radii(10, 0.4), gears.radii(25, -0.4)
        self.assertAlmostEqual(pinion[0] + jaw[0], math.hypot(25.9, 9.05), delta=1e-6)
        self.assertAlmostEqual(gears.MODULE, 1.568, delta=0.001)

    def test_each_tooth_tip_clears_the_other_root(self):
        centres = math.hypot(25.9, 9.05)
        pinion, jaw = gears.radii(10, 0.4), gears.radii(25, -0.4)
        self.assertGreater(centres - pinion[1] - jaw[2], 0.3)
        self.assertGreater(centres - jaw[1] - pinion[2], 0.3)

    def test_the_outlines_have_the_teeth_and_stay_between_root_and_tip(self):
        for teeth, shift in ((10, 0.4), (25, -0.4)):
            pitch, tip, root = gears.radii(teeth, shift)
            r = [math.hypot(x, y) for x, y in gears.outline(teeth, shift)]
            self.assertAlmostEqual(max(r), tip, delta=0.01)
            self.assertGreaterEqual(min(r), root - 0.01)
            out = [value > pitch for value in r]
            self.assertEqual(sum(a and not b for a, b in zip(out, out[1:] + out[:1])), teeth)

    def test_the_teeth_are_not_pointed(self):
        tip = gears.radii(10, 0.4)[1]
        top = [(x, y) for x, y in gears.outline(10, 0.4) if math.hypot(x, y) > tip - 0.005 and abs(math.atan2(y, x)) < 0.3]
        self.assertGreater(max(y for _, y in top) - min(y for _, y in top), 0.4)

    def test_the_servo_range_moves_the_jaws_as_far_as_today(self):
        self.assertEqual((gears.jaw_opening(180), gears.jaw_opening(0)), (0.0, 72.0))
        self.assertEqual((gears.horn_direction(180), gears.horn_direction(0)), (270.0, 90.0))


SERVO = range(0, 181, 3)


def is_empty(source):
    """OpenSCAD finds nothing in this 2D shape: it refuses to write an empty object. (Given a thickness first: for an empty
    flat shape it only says "not a 2D object", which a real fault could say too.)"""
    with tempfile.TemporaryDirectory() as folder:
        try:
            gears.render(f"linear_extrude(1) {{ {source} }}", Path(folder) / "empty.stl")
        except RuntimeError as error:
            if "top level object is empty" in str(error):
                return True
            raise
        return False


def overlaps(pairs):
    """Whether any pair of shapes shares some area (one render, so a whole sweep costs little)."""
    return not is_empty("union() { " + " ".join(f"intersection() {{ {a} {b} }}" for a, b in pairs) + " }")


def circle(x, y, radius):
    return f"translate([{x}, {y}]) circle(r={radius}, $fn=90);"


def triangles(path):
    points = [tuple(round(float(c), 4) for c in found)
              for found in re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", Path(path).read_text(encoding="ascii"))]
    return [points[i:i + 3] for i in range(0, len(points), 3)]


def is_closed(tris):
    edges = Counter(frozenset((a, b)) for t in tris for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])))
    return bool(edges) and set(edges.values()) == {2}


def pieces(tris):
    parent = {}

    def root(p):
        while parent.setdefault(p, p) != p:
            parent[p] = parent[parent[p]]
            p = parent[p]
        return p

    for a, b, c in tris:
        parent[root(b)] = root(a)
        parent[root(c)] = root(a)
    return len({root(t[0]) for t in tris})


def bounds(path):
    points = [p for tri in triangles(path) for p in tri]
    return tuple((min(p[i] for p in points), max(p[i] for p in points)) for i in range(3))


class MotionTest(unittest.TestCase):
    def test_the_gears_never_overlap(self):
        self.assertFalse(overlaps([(gears.posed_scad(p, s), gears.posed_scad("jaw_gear", s))
                                   for s in SERVO for p in ("pinion_lower", "pinion_upper")]))

    def test_the_teeth_stay_close_enough_to_drive(self):
        for s in range(0, 181, 12):
            for nudge in (-4, 4):                       # a pinion turned this far alone must hit a tooth
                self.assertTrue(overlaps([(gears.posed_scad("pinion_lower", s, nudge),
                                           gears.posed_scad("jaw_gear", s))]), (s, nudge))

    def test_the_horn_and_its_tab_never_touch_the_jaw_gear(self):
        # the tab is part of the lower layer (checked above); the horn arm lies in the upper layer
        self.assertFalse(overlaps([(gears.posed_scad("horn", s), gears.posed_scad("jaw_gear", s)) for s in SERVO]))

    def test_the_jaw_gear_can_be_reseated_two_teeth_open_or_one_closed(self):
        """Spare teeth: the jaw can be set more open (+) or more closed (-) against the servo, and the gears still work."""
        for teeth in (-1, 1, 2):
            shift = teeth * 360 / gears.TEETH_GEAR                  # one tooth of the jaw gear

            def jaw(servo):
                return (f"translate([{gears.PIVOT[0]}, {gears.PIVOT[1]}]) rotate([0, 0, {gears.jaw_opening(servo) + shift}]) "
                        f"{gears.part_scad('jaw_gear')}")

            self.assertFalse(overlaps([(gears.posed_scad(p, s), jaw(s))
                                       for s in SERVO for p in ("pinion_lower", "pinion_upper", "horn")]), teeth)
            for s in range(0, 181, 12):
                for nudge in (-4, 4):
                    self.assertTrue(overlaps([(gears.posed_scad("pinion_lower", s, nudge), jaw(s))]), (teeth, s, nudge))

    def test_a_horn_fitted_a_little_off_still_clears_the_jaw_gear(self):
        """The horn goes on the nearest spline step, up to about 9 degrees off: nothing may touch just past either end."""
        past = [s for end in (-10, 180) for s in range(end, end + 11)]
        self.assertFalse(overlaps([(gears.posed_scad(p, s), gears.posed_scad("jaw_gear", s))
                                   for s in past for p in ("pinion_lower", "pinion_upper", "horn")]))

    def test_the_overlap_check_can_see_a_collision(self):
        self.assertTrue(overlaps([(gears.posed_scad("horn", 0), gears.posed_scad("horn", 0))]))
        self.assertFalse(overlaps([(circle(0, 0, 1), circle(5, 0, 1))]))


class FileTest(unittest.TestCase):
    def test_all_files_are_made_and_each_stl_is_one_closed_piece(self):
        with tempfile.TemporaryDirectory() as folder:
            built = {path.name: path for path in gears.build(Path(folder))}
            self.assertEqual(sorted(built), ["jaw_gear.dxf", "jaw_gear.stl", "pinion.stl", "pinion_lower.dxf",
                                             "pinion_upper.dxf"])
            for name, path in built.items():
                self.assertGreater(path.stat().st_size, 1000, name)
            for name, height in (("pinion.stl", 6.0), ("jaw_gear.stl", 3.0)):
                tris = triangles(built[name])
                self.assertTrue(is_closed(tris), name)
                self.assertEqual(pieces(tris), 1, name)
                z = [p[2] for t in tris for p in t]
                self.assertEqual((min(z), max(z)), (0.0, height), name)

    def test_every_part_to_cut_is_one_piece(self):
        """The horn pocket once cut two tooth tips loose from the upper layer: a laser would cut them out as scraps."""
        with tempfile.TemporaryDirectory() as folder:
            for name in gears.PARTS:
                solid = gears.render(f"linear_extrude(1) {gears.part_scad(name)}", Path(folder) / f"{name}.stl")
                self.assertEqual(pieces(triangles(solid)), 1, name)

    def test_the_holes_are_where_the_old_parts_have_them(self):
        jaw = gears.part_scad("jaw_gear")
        # 2.65 (the screw grips) and 2.99 (it passes through): the sizes of the owner's MG996R parts, where the screws fit
        for x, hole in ((0.0, 2.65 / 2), (9.0, 2.99 / 2)):
            self.assertTrue(is_empty(f"intersection() {{ {jaw} {circle(x, 0, hole - 0.012)} }}"), x)
            ring = f"difference() {{ {circle(x, 0, hole + 0.9)} {circle(x, 0, hole + 0.012)} }}"
            self.assertTrue(is_empty(f"difference() {{ {ring} {jaw} }}"), x)
        lower = gears.part_scad("pinion_lower")
        self.assertTrue(is_empty(f"intersection() {{ {lower} {circle(0, 0, 3.55)} }}"))
        slot = f"hull() {{ {circle(10.25, 0, 0.95)} {circle(15.27, 0, 0.95)} }}"
        self.assertTrue(is_empty(f"intersection() {{ {lower} {slot} }}"))
        ring = f"difference() {{ {circle(0, 0, 4.8)} {circle(0, 0, 3.7)} }}"
        self.assertTrue(is_empty(f"difference() {{ {ring} {lower} }}"))

    def test_the_laser_cut_width_can_be_allowed_for(self):
        """The cutter burns away a strip as wide as its kerf: outlines are drawn half of it larger, holes smaller."""
        probe = circle(0, 0, 2.65 / 2 - 0.04)                       # just inside the pivot hole
        self.assertTrue(is_empty(f"intersection() {{ {gears.part_scad('jaw_gear')} {probe} }}"))
        wide = gears.part_scad("jaw_gear", kerf=0.15)
        self.assertFalse(is_empty(f"intersection() {{ {wide} {probe} }}"))
        outer = f"difference() {{ {circle(0, 0, 6.56)} {circle(0, 0, 6.52)} }}"       # just outside the hub
        away = "translate([0, -20]) square([5, 14.8]);"                               # between the teeth and the arm
        self.assertTrue(is_empty(f"intersection() {{ {gears.part_scad('jaw_gear')} {outer} {away} }}"))
        self.assertFalse(is_empty(f"intersection() {{ {wide} {outer} {away} }}"))
        with tempfile.TemporaryDirectory() as folder:
            plain, cut = Path(folder) / "plain", Path(folder) / "cut"
            gears.build(plain)
            gears.build(cut, kerf=0.15)
            self.assertNotEqual((plain / "jaw_gear.dxf").read_text(), (cut / "jaw_gear.dxf").read_text())
            self.assertEqual(bounds(plain / "jaw_gear.stl"), bounds(cut / "jaw_gear.stl"))     # printing: no kerf

    def test_the_inner_corners_of_the_teeth_are_rounded(self):
        """A sharp corner where a tooth meets the wheel is where a small tooth cracks: it is filled with a small round."""
        closed_line = math.degrees(math.atan2(gears.PIVOT[1], gears.PIVOT[0]))
        for name, teeth, shift, turn in (("jaw_gear", 25, -0.4, closed_line + 180),
                                         ("pinion_lower", 10, 0.4, closed_line - 270 - 18)):
            root = gears.radii(teeth, shift)[2]
            x, y = gears.outline(teeth, shift)[0]                      # where a flank meets the root; the gap is before it
            angle = math.atan2(y, x) - 0.06 / root + math.radians(turn)
            probe = circle((root + 0.05) * math.cos(angle), (root + 0.05) * math.sin(angle), 0.025)
            self.assertFalse(is_empty(f"intersection() {{ {gears.part_scad(name)} {probe} }}"), name)

    def test_the_closed_side_ends_after_one_spare_tooth(self):
        """The outermost tooth there was never used and stuck out towards the ball with the gripper open."""
        pitch, tip, _ = gears.radii(25, -0.4)
        closed_line = math.degrees(math.atan2(gears.PIVOT[1], gears.PIVOT[0])) + 180
        for teeth, there in ((-4, True), (-3, True), (0, True), (1, True), (2, True), (3, False), (4, False)):
            # teeth are counted from the one on the line to the servo shaft, + towards the closed side's end
            angle = math.radians(closed_line + teeth * 360 / 25)
            probe = circle((tip - 0.5) * math.cos(angle), (tip - 0.5) * math.sin(angle), 0.1)
            self.assertEqual(not is_empty(f"intersection() {{ {gears.part_scad('jaw_gear')} {probe} }}"), there, teeth)

    def test_the_round_body_is_trimmed_to_an_arm_for_the_second_screw(self):
        jaw = gears.part_scad("jaw_gear")

        def at(radius, degrees, size=0.3):
            angle = math.radians(degrees)
            return circle(round(radius * math.cos(angle), 4), round(radius * math.sin(angle), 4), size)

        for degrees in (35, 55, 300, 330):                      # either side of the arm: the old round body is gone
            self.assertTrue(is_empty(f"intersection() {{ {jaw} {at(10.5, degrees)} }}"), degrees)
        for radius, degrees in ((12.8, 0), (3.5, 45), (3.5, 300)):       # the arm's end and the hub round the pivot stay
            self.assertFalse(is_empty(f"intersection() {{ {jaw} {at(radius, degrees, 0.1)} }}"), (radius, degrees))
        ahead = "translate([13.1, -30]) square([30, 60]);"               # nothing reaches further towards the tips
        self.assertTrue(is_empty(f"intersection() {{ {jaw} {ahead} }}"))

    def test_the_jaw_gear_has_three_holes_with_enough_material_round_them(self):
        jaw = gears.part_scad("jaw_gear")
        for degrees in (112, 156, 200):
            x, y = (round(10.8 * f(math.radians(degrees)), 4) for f in (math.cos, math.sin))
            self.assertTrue(is_empty(f"intersection() {{ {jaw} {circle(x, y, 2.95)} }}"), degrees)
            ring = f"difference() {{ {circle(x, y, 5.0)} {circle(x, y, 3.05)} }}"          # 2 mm all round
            self.assertTrue(is_empty(f"difference() {{ {ring} {jaw} }}"), degrees)

    def test_the_backlash_can_be_changed(self):
        self.assertNotEqual(gears.part_scad("jaw_gear", 0.4), gears.part_scad("jaw_gear"))


class PreviewTest(unittest.TestCase):
    def test_the_preview_picture_is_made(self):
        with tempfile.TemporaryDirectory() as folder:
            picture = gears.preview(Path(folder) / "preview.png")
            self.assertEqual(picture.read_bytes()[1:4], b"PNG")
            self.assertGreater(picture.stat().st_size, 5000)


if __name__ == "__main__":
    unittest.main()
