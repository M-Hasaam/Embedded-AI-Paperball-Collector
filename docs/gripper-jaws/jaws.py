"""Longer angular jaws for the gripper in two sizes, for laser cutting or 3D printing. See README.md.

Each new jaw is the old one's gear end (parts 27 and 28, unchanged) with a new finger. Jaw frame: u = mm along the jaw from
its pivot, h = mm out from the gripper's centre line, which is PIVOT_TO_CENTRE from each pivot (v = h - PIVOT_TO_CENTRE).
Part 27 is drawn with x = u, y = v; part 28 with x = -u, y = v.
"""
import argparse
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / "gripper-reduction" / "stl"
sys.path.insert(0, str(HERE.parent / "gripper-gears"))

import gears  # noqa: E402  (for OpenSCAD: gears.render)

PIVOT_TO_CENTRE = 9.05
THICKNESS = 3.0
KEEP_U = 11.0                   # the old jaw is kept up to here: its gear teeth and screw holes
# Each size is named after how far its tips reach from the pivots. The finger as (u, h): the inner face from the root to
# the tip, then the outer face back; grips_to: where the bumps on the inner face end.
SHAPES = {
    69: dict(inner=((10.0, 4.95), (18.0, 6.5), (33.0, 27.5), (51.0, 30.0), (62.0, 19.0), (67.0, 7.0)),
             outer=((69.0, 11.5), (66.0, 23.0), (54.0, 37.0), (30.0, 35.5), (12.0, 13.0), (10.0, 12.8)), grips_to=58.0),
    57: dict(inner=((10.0, 4.95), (18.0, 6.5), (30.0, 24.5), (43.0, 29.0), (51.0, 20.0), (55.0, 8.0)),
             outer=((57.0, 12.5), (55.0, 23.0), (45.0, 36.0), (28.0, 34.0), (12.0, 13.0), (10.0, 12.8)), grips_to=49.0),
    # for balls from 4 to 8 cm: long, shallow jaws that stay near the middle, so that small balls cannot drop through, and
    # that open wide enough for big ones
    "4to8": dict(inner=((10.0, 4.95), (18.0, 6.5), (29.3, 11.1), (46.0, 9.3), (55.4, 7.2), (58.7, 3.0)),
                 outer=((60.4, 6.4), (57.0, 12.8), (47.0, 17.6), (30.0, 20.0), (18.0, 15.0), (12.0, 13.0), (10.0, 12.8)),
                 grips_to=0.0, teeth=(23.0, 52.0)),       # saw teeth from here to here, instead of round bumps
}
EASE, EASE_STEPS = 7.0, 12       # the first bend of the inner face is a curve reaching this far past it
GRIP_FROM, GRIP_PITCH, GRIP_RADIUS = 24.0, 6.0, 1.1                             # bumps on the inner face
TOOTH_PITCH, TOOTH_DEPTH = 3.6, 1.3           # saw teeth: cut into the inner face, so the room for the ball is unchanged
BLUNT = 0.8                     # radius on the finger's outer corners, so the tips do not snap
FILLET = 0.6                    # radius in its inner corners
ROUND = 48


def _loops(part):
    """(outline, holes) of the old jaw in (u, v)."""
    text = (OLD / f"part_{part}.stl").read_text(encoding="ascii")
    points = [tuple(map(float, m)) for m in re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text)]
    edges = set()
    for i in range(0, len(points), 3):
        triangle = points[i:i + 3]
        if any(abs(p[2]) > 1e-4 for p in triangle):
            continue
        corners = [(round(p[0], 3), round(p[1], 3)) for p in triangle]
        for a, b in zip(corners, corners[1:] + corners[:1]):
            if (b, a) in edges:
                edges.remove((b, a))
            else:
                edges.add((a, b))
    following, found = dict(edges), []
    while following:
        start, point = following.popitem()
        loop = [start]
        while point != start:
            loop.append(point)
            point = following.pop(point)
        found.append(loop)
    found.sort(key=lambda l: -abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(l, l[1:] + l[:1]))))
    along = 1 if part == 27 else -1
    found = [[(along * x, y) for x, y in loop] for loop in found]
    return found[0], found[1:]


def inner_face(size):
    """The inner face as it is cut: the design points, with the bend near the gear end rounded off into a curve, so that no
    corner sticks out towards the ball."""
    start, bend, after = SHAPES[size]["inner"][:3]
    share = EASE / (after[0] - bend[0])
    end = (bend[0] + share * (after[0] - bend[0]), bend[1] + share * (after[1] - bend[1]))
    curve = []
    for i in range(EASE_STEPS + 1):
        s = i / EASE_STEPS
        curve.append(tuple((1 - s) ** 2 * start[k] + 2 * s * (1 - s) * bend[k] + s ** 2 * end[k] for k in (0, 1)))
    return tuple(curve) + SHAPES[size]["inner"][2:]


def notches(size):
    """The cuts that make saw teeth in the inner face, as triangles of (u, h). Each ramps down gently towards the tip and
    comes up steeply, so the steep side faces back and catches a ball that tries to slide out."""
    if "teeth" not in SHAPES[size]:
        return []
    first, last = SHAPES[size]["teeth"]
    path = inner_face(size)
    spots, walked = [], 0.0
    for (u0, h0), (u1, h1) in zip(path, path[1:]):
        length = math.hypot(u1 - u0, h1 - h0)
        spots.append((walked, length, (u0, h0), ((u1 - u0) / length, (h1 - h0) / length)))
        walked += length

    def at(distance, outwards):
        start, length, (u, h), (du, dh) = next(s for s in reversed(spots) if s[0] <= distance)
        along = distance - start
        return (u + du * along - dh * outwards, h + dh * along + du * outwards)

    def along_to(u):
        start, length, (u0, _), (du, _) = next(s for s in reversed(spots) if s[2][0] <= u)
        return start + (u - u0) / du

    found, distance = [], along_to(first)
    while distance + TOOTH_PITCH <= along_to(last):
        found.append([at(distance, -0.05), at(distance + 0.65 * TOOTH_PITCH, TOOTH_DEPTH),
                      at(distance + 0.85 * TOOTH_PITCH, -0.05)])
        distance += TOOTH_PITCH
    return found


def label(size):
    """How a size is called in file names."""
    return "4to8cm" if size == "4to8" else f"{size}mm"


def grips(size):
    """Centres (u, h) of the bumps along the inner face of this size."""
    shape = SHAPES[size]
    centres, walked, due = [], 0.0, 0.0
    path = inner_face(size)
    for (u0, h0), (u1, h1) in zip(path, path[1:]):
        length = math.hypot(u1 - u0, h1 - h0)
        while due <= walked + length:
            share = (due - walked) / length
            u, h = u0 + share * (u1 - u0), h0 + share * (h1 - h0)
            if GRIP_FROM <= u <= shape["grips_to"]:
                centres.append((u, h))
            due += GRIP_PITCH
        walked += length
    return centres


def _polygon(points):
    return "polygon([" + ", ".join(f"[{x:.4f}, {y:.4f}]" for x, y in points) + "]);"


def uv_scad(part, size):
    """One jaw of this size as a 2D shape in the (u, v) frame."""
    outline, holes = _loops(part)
    c = PIVOT_TO_CENTRE
    body = f"offset(r={BLUNT}, $fn={ROUND}) offset(delta={-BLUNT}) {_polygon([(u, h - c) for u, h in inner_face(size) + SHAPES[size]["outer"]])}"
    bumps = " ".join(f"translate([{u:.4f}, {h - c:.4f}]) circle(r={GRIP_RADIUS}, $fn={ROUND});" for u, h in grips(size))
    finger = f"union() {{ {body} {bumps} }}"
    finger = f"offset(r={-FILLET}, $fn={ROUND}) offset(r={FILLET}, $fn={ROUND}) {finger}"
    # the rounding stays out of the old gear end, whose teeth must not change
    finger = f"intersection() {{ {finger} translate([10, -40]) square([100, 100]); }}"
    end = f"intersection() {{ {_polygon(outline)} translate([-20, -30]) square([{20 + KEEP_U}, 60]); }}"
    cuts = [_polygon(hole) for hole in holes]
    cuts += [_polygon([(u, h - c) for u, h in notch]) for notch in notches(size)]
    return f"difference() {{ union() {{ {end} {finger} }} union() {{ {' '.join(cuts)} }} }}"


def _as_drawn(part, shape):
    return shape if part == 27 else f"mirror([1, 0, 0]) {shape}"


def old_scad(part):
    """The old jaw's outline with its holes, as drawn."""
    outline, holes = _loops(part)
    cut = " ".join(_polygon(hole) for hole in holes)
    return _as_drawn(part, f"difference() {{ {_polygon(outline)} union() {{ {cut} }} }}")


def part_scad(part, size, kerf=0.0):
    """One new jaw as drawn (the same frame as the old part's STL). With a kerf, outlines half of it larger, holes smaller."""
    shape = _as_drawn(part, uv_scad(part, size))
    return f"offset(delta={kerf / 2:.4f}) {shape}" if kerf else shape


def build(out_dir, kerf=0.0):
    """DXF files for laser cutting (allowing for the kerf) and STL files for printing, in out_dir."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    made = []
    for size in SHAPES:
        for part in (27, 28):
            name = f"jaw_{label(size)}_{part}"
            made.append(gears.render(part_scad(part, size, kerf), out_dir / f"{name}.dxf"))
            made.append(gears.render(f"linear_extrude({THICKNESS}) {part_scad(part, size)}", out_dir / f"{name}.stl"))
    return made


def main():
    parser = argparse.ArgumentParser(description="Build the files of all the longer gripper jaws.")
    parser.add_argument("--kerf", type=float, default=0.0,
                        help="width your laser burns away, in mm, allowed for in the DXF files (default %(default)s)")
    args = parser.parse_args()
    for path in build(HERE / "files", args.kerf):
        print(path)


if __name__ == "__main__":
    main()
