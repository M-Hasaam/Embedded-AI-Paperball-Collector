"""Checks of the one DXF that goes to the laser cutter."""
import cmath
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import sheet  # noqa: E402


def read_back(path):
    """The closed outlines of a DXF made of old-style POLYLINEs, read independently of sheet.py: (header, outlines)."""
    lines = path.read_text(encoding="ascii").split("\n")
    pairs = [(int(lines[i]), lines[i + 1].strip()) for i in range(0, len(lines) - 1, 2)]
    header, outlines, current, entity, variable, x = {}, [], None, None, None, None
    for code, value in pairs:
        if code == 9:
            variable = value
        elif variable and code in (1, 70):
            header[variable], variable = value, None
        if code == 0:
            entity = value
            if value == "POLYLINE":
                current = {"points": [], "closed": False}
            elif value == "SEQEND":
                outlines.append(current)
                current = None
        elif current is not None and entity == "POLYLINE" and code == 70:
            current["closed"] = bool(int(value) & 1)
        elif current is not None and entity == "VERTEX" and code == 10:
            x = float(value)
        elif current is not None and entity == "VERTEX" and code == 20:
            current["points"].append((x, float(value)))
    return header, outlines


def edges(points):
    return list(zip(points, points[1:] + points[:1]))


def signed_area(points):
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in edges(points)) / 2


def length(points):
    return sum(math.dist(a, b) for a, b in edges(points))


def inside(point, polygon):
    x, y = point
    crossings = sum(1 for (ax, ay), (bx, by) in edges(polygon)
                    if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay))
    return crossings % 2 == 1


def to_segment(p, a, b):
    ax, ay, dx, dy = a[0], a[1], b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def cross(a, b):
    """Whether two segments cross each other."""
    side = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(*a, b[0]) * side(*a, b[1]) < 0 and side(*b, a[0]) * side(*b, a[1]) < 0


def apart(a, b):
    """The shortest distance between two outlines that do not overlap; 0 if they cross or one is in the other."""
    if inside(a[0], b) or inside(b[0], a) or any(cross(e, f) for e in edges(a) for f in edges(b)):
        return 0.0
    return min(to_segment(p, *e) for one, other in ((a, b), (b, a)) for p in one for e in edges(other))


def motion(source, placed):
    """(turn, shift) as complex numbers taking `source` onto `placed` without mirroring or scaling, or None."""
    if len(source) != len(placed) or abs(length(source) - length(placed)) > 0.05:
        return None
    ring = lambda pts: [complex(*p) for p in (pts if signed_area(pts) > 0 else pts[::-1])]
    a, b = ring(source), ring(placed)
    n = len(a)
    centre_a, centre_b = sum(a) / n, sum(b) / n
    far = max(range(n), key=lambda i: abs(a[i] - centre_a))
    for k in range(n):                                    # which vertex of `placed` is vertex `far` of the source
        if abs(abs(b[k] - centre_b) - abs(a[far] - centre_a)) > 0.005:
            continue
        turn = cmath.rect(1, cmath.phase(b[k] - centre_b) - cmath.phase(a[far] - centre_a))
        shift = centre_b - turn * centre_a
        if all(abs(turn * a[(far + i) % n] + shift - b[(k + i) % n]) < 0.01 for i in range(n)):
            return turn, shift
    return None


class SheetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            cls.header, cls.outlines = read_back(sheet.build(Path(folder) / "sheet.dxf"))
        shapes = [o["points"] for o in cls.outlines]
        within = lambda a, b: abs(signed_area(a)) < abs(signed_area(b)) and inside(a[0], b)
        cls.parts = [a for a in shapes if not any(a is not b and within(a, b) for b in shapes)]

    def test_it_holds_the_two_jaws_and_the_three_gear_pieces(self):
        names = [path.name for path in sheet.PARTS]
        self.assertEqual(names, ["jaw_4to8cm_27.dxf", "jaw_4to8cm_28.dxf", "jaw_gear.dxf", "pinion_lower.dxf",
                                 "pinion_upper.dxf"])
        self.assertEqual(len(self.parts), 5)
        # 5 outlines and the holes: jaw 27 two, jaw 28 one, jaw gear five, servo gear's lower layer two (boss and slot)
        self.assertEqual(len(self.outlines), 5 + 2 + 1 + 5 + 2)

    def test_every_outline_is_closed_and_in_millimetres(self):
        self.assertTrue(all(o["closed"] and len(o["points"]) >= 8 for o in self.outlines))
        self.assertEqual(self.header.get("$INSUNITS"), "4")

    def test_each_part_is_as_in_its_own_file_only_turned_and_moved(self):
        left = [o["points"] for o in self.outlines]
        for path in sheet.PARTS:
            source = sorted(sheet.outlines(path), key=lambda s: -abs(signed_area(s)))
            found = [(shape, move) for shape in self.parts for move in [motion(source[0], shape)] if move]
            self.assertEqual(len(found), 1, f"{path.name}: its outline is on the sheet {len(found)} times")
            shape, (turn, shift) = found[0]
            left.remove(shape)
            for hole in source[1:]:                       # every hole must have moved exactly as its part did
                moved = [turn * complex(*p) + shift for p in hole]
                match = [other for other in left if len(other) == len(hole) and
                         all(min(abs(m - complex(*p)) for p in other) < 0.01 for m in moved)]
                self.assertEqual(len(match), 1, f"{path.name}: a hole is not where it belongs")
                left.remove(match[0])
        self.assertEqual(left, [])

    def test_the_screw_holes_keep_their_sizes(self):
        diameters = []
        for o in self.outlines:
            points = o["points"]
            centre = (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))
            radii = [math.dist(p, centre) for p in points]
            if max(radii) - min(radii) < 0.01:
                diameters.append(2 * sum(radii) / len(radii))
        for hole, how_many in ((2.65, 2), (2.99, 1)):
            self.assertGreaterEqual(sum(abs(d - hole) <= 0.015 for d in diameters), how_many, (hole, sorted(diameters)))

    def test_the_parts_are_at_least_2_mm_apart(self):
        for i, a in enumerate(self.parts):
            for j, b in enumerate(self.parts[i + 1:], i + 1):
                self.assertGreaterEqual(apart(a, b), 2.0, (i, j))

    def test_the_sheet_is_compact(self):
        xs = [p[0] for shape in self.parts for p in shape]
        ys = [p[1] for shape in self.parts for p in shape]
        self.assertAlmostEqual(min(xs), 2.0, delta=0.01)
        self.assertAlmostEqual(min(ys), 2.0, delta=0.01)
        self.assertLessEqual(max(xs) + 2.0, 78.0)        # the piece of material it takes, with a 2 mm rim
        self.assertLessEqual(max(ys) + 2.0, 70.0)


if __name__ == "__main__":
    unittest.main()
