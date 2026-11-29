"""One DXF for the laser cutter: the two 4 to 8 cm jaws and the three pieces of the new gears, nested closely.

It takes the shapes from the parts' own DXF files, so rebuild those first if a shape changes. Written as closed outlines
(DXF R12 POLYLINE) in millimetres, on one layer, CUT.
"""
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
DOCS = HERE.parent
OUT = HERE / "gripper_cut_sheet.dxf"
JAWS, GEARS = DOCS / "gripper-jaws" / "files", DOCS / "gripper-gears" / "files"
# Each part: its file, how far it is turned (degrees, anticlockwise), and where the lower left of the turned part goes.
# The places were found by trying many orders and angles; test_sheet.py checks that the parts stay 2 mm apart.
PLACES = ((JAWS / "jaw_4to8cm_27.dxf", 355, 0.0, 25.8),
          (JAWS / "jaw_4to8cm_28.dxf", 0, 1.2, 42.6),
          (GEARS / "jaw_gear.dxf", 155, 18.6, 0.0),
          (GEARS / "pinion_lower.dxf", 95, 52.2, 0.0),
          (GEARS / "pinion_upper.dxf", 0, 0.0, 0.0))
PARTS = [place[0] for place in PLACES]
MARGIN = 2.0                    # from the corner of the sheet


def outlines(path):
    """The closed outlines in a DXF of single LINEs (as OpenSCAD writes them), as lists of points."""
    lines = Path(path).read_text(encoding="ascii").split("\n")
    pairs = [(lines[i].strip(), lines[i + 1].strip()) for i in range(0, len(lines) - 1, 2)]
    segments, values = [], None
    for code, value in pairs:
        if code == "0":
            if values:
                segments.append(((values["10"], values["20"]), (values["11"], values["21"])))
            values = {} if value == "LINE" else None
        elif values is not None and code in ("10", "20", "11", "21"):
            values[code] = float(value)
    key = lambda p: (round(p[0], 3), round(p[1], 3))                  # ends closer than this are the same point
    ends = {}
    for a, b in segments:
        a, b = key(a), key(b)
        if a != b:
            ends.setdefault(a, []).append(b)
            ends.setdefault(b, []).append(a)
    loose = sorted(p for p, others in ends.items() if len(others) != 2)
    if loose:
        raise ValueError(f"{Path(path).name}: the outline is not simply closed at {loose[:3]}")
    found = []
    while ends:
        start = next(iter(ends))
        loop, before, point = [start], start, ends[start][0]
        while point != start:
            loop.append(point)
            first, second = ends[point]
            before, point = point, second if first == before else first
        for p in loop:
            del ends[p]
        found.append(loop)
    return found


def layout():
    """Every outline turned and moved to its place on the sheet."""
    placed = []
    for path, degrees, x, y in PLACES:
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        shapes = [[(px * c - py * s, px * s + py * c) for px, py in shape] for shape in outlines(path)]
        left = min(p[0] for shape in shapes for p in shape)
        bottom = min(p[1] for shape in shapes for p in shape)
        placed += [[(p[0] - left + x + MARGIN, p[1] - bottom + y + MARGIN) for p in shape] for shape in shapes]
    return placed


def build(out=OUT):
    shapes = layout()
    points = [p for shape in shapes for p in shape]
    top = (max(p[0] for p in points) + MARGIN, max(p[1] for p in points) + MARGIN)
    dxf = [0, "SECTION", 2, "HEADER", 9, "$ACADVER", 1, "AC1009", 9, "$INSUNITS", 70, 4, 9, "$MEASUREMENT", 70, 1,
           9, "$EXTMIN", 10, 0.0, 20, 0.0, 9, "$EXTMAX", 10, round(top[0], 3), 20, round(top[1], 3), 0, "ENDSEC",
           0, "SECTION", 2, "TABLES", 0, "TABLE", 2, "LAYER", 70, 1,
           0, "LAYER", 2, "CUT", 70, 0, 62, 1, 6, "CONTINUOUS", 0, "ENDTAB", 0, "ENDSEC",
           0, "SECTION", 2, "ENTITIES"]
    # holes first, outlines last: a part should be cut free only after what is inside it
    for shape in sorted(shapes, key=lambda s: (max(p[0] for p in s) - min(p[0] for p in s))
                        * (max(p[1] for p in s) - min(p[1] for p in s))):
        dxf += [0, "POLYLINE", 8, "CUT", 66, 1, 70, 1, 10, 0.0, 20, 0.0, 30, 0.0]
        for x, y in shape:
            dxf += [0, "VERTEX", 8, "CUT", 10, f"{x:.4f}", 20, f"{y:.4f}", 30, 0.0]
        dxf += [0, "SEQEND", 8, "CUT"]
    dxf += [0, "ENDSEC", 0, "EOF"]
    out = Path(out)
    out.write_text("\n".join(str(value) for value in dxf) + "\n", encoding="ascii")
    return out


if __name__ == "__main__":
    path = build()
    points = [p for shape in layout() for p in shape]
    print(path)
    print(f"{len(PARTS)} parts, {len(layout())} closed outlines, "
          f"{max(p[0] for p in points) + MARGIN:.1f} x {max(p[1] for p in points) + MARGIN:.1f} mm")
