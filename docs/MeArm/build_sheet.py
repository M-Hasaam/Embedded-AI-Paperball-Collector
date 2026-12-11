"""Builds the full MeArm laser sheet with the MG996R plates and the new gripper.

Starts from MG996R/MeArmV1.0-MG996R.dxf and
  * moves every part number (and the attribution text) off the cut path onto its own layer, LABELS_ENGRAVE, so the
    laser can engrave it lightly or skip it instead of cutting the digits out of every part;
  * replaces the old gripper gears (parts 26, 29, 30) with the 2.5:1 gears from ../gripper/gears/files;
  * keeps the small (original) jaws 27 and 28 on layer CUT_SMALL_JAWS;
  * adds a second sheet below the first with the long 4 to 8 cm jaws (../gripper/jaws/files) on layer CUT_LONG_JAWS.

Run:  python build_sheet.py     (needs ezdxf, shapely, matplotlib, numpy)
Layers: CUT (everything that is cut), CUT_SMALL_JAWS / CUT_LONG_JAWS (cut one of the two jaw pairs), SHEET_FRAME (the
300 x 200 mm guide, never cut), LABELS_ENGRAVE (numbers: engrave lightly, or switch off).
All sizes in the file are centimetres (like the original MeArm file).
"""
import math
import sys
from pathlib import Path

import ezdxf
from ezdxf import bbox
from ezdxf import path as ezpath
from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely import affinity
from shapely.geometry import Polygon, box
from shapely.ops import unary_union
from shapely.prepared import prep

HERE = Path(__file__).resolve().parent
DOCS = HERE.parent
SOURCE = HERE / "MG996R" / "MeArmV1.0-MG996R.dxf"
OUT_DIR = HERE / "MG996R-new-claw"
OUT = OUT_DIR / "MeArmV1.0-MG996R-newclaw.dxf"
JAWS, GEARS = DOCS / "gripper" / "jaws" / "files", DOCS / "gripper" / "gears" / "files"
sys.path.insert(0, str(DOCS / "gripper" / "cut-sheet"))
import sheet as gripper_sheet          # noqa: E402  (reads the outlines of the gripper DXF files)

FRAME = (-23.96322, -20.71493, 6.03678, -0.71493)              # the 300 x 200 mm guide rectangle (cm)
PLATE_TEXT = (-3.95, -15.1, -1.1, -7.5)                        # "Based on the MeArm.io CC-BY-SA" cut into the base plate
OLD_GEARS = ((-9.23, -3.41, -6.62, -0.90),                      # part 29
             (-7.65, -4.38, -4.36, -1.86),                      # part 30
             (-11.94, -17.39, -8.95, -14.12))                   # part 26
GAP = 0.15                                                      # cm kept between parts
SHEET2_DY = -(FRAME[3] - FRAME[1]) - 2.0                         # the second sheet sits below the first
LABEL_H = 0.22                                                  # height of the numbers added for new parts, cm
LAYERS = {"CUT": 1, "CUT_SMALL_JAWS": 1, "CUT_LONG_JAWS": 1, "SHEET_FRAME": 8, "LABELS_ENGRAVE": 5}


# ---- which entities are numbers / text ----------------------------------------------------------------------------
def extents(entity):
    b = bbox.extents([entity])
    return b.extmin.x, b.extmin.y, b.extmax.x, b.extmax.y


def inside(inner, outer, tol=1e-6):
    return inner[0] >= outer[0] - tol and inner[1] >= outer[1] - tol and inner[2] <= outer[2] + tol and inner[3] <= outer[3] + tol


def label_entities(msp):
    """The entities that are digits or text, not cuts: found from their size (digits are up to 0.27 cm tall, the licence text 0.05), the
    positions of the title, the licence text and the text cut into the base plate."""
    boxes = {id(e): extents(e) for e in msp if e.dxftype() == "SPLINE"}
    found = set()
    for e in msp:
        if e.dxftype() != "SPLINE":
            continue
        x0, y0, x1, y1 = boxes[id(e)]
        big = max(x1 - x0, y1 - y0)
        circle = len(e.control_points) == 16 and abs((x1 - x0) - (y1 - y0)) < 0.02 and big > 0.25    # a screw hole
        outside_frame = x0 > FRAME[2] or y1 > FRAME[3] or x1 < FRAME[0] or y0 < FRAME[1]
        in_plate_text = inside((x0, y0, x1, y1), PLATE_TEXT) and big < 1.2 and not circle
        if outside_frame or in_plate_text or (big <= 0.27 and not circle):
            found.add(id(e))
    glyphs = [boxes[i] for i in found ]
    for e in msp:                                                           # the holes inside 0, 6, 8, 9, 4, A, B ...
        if e.dxftype() == "SPLINE" and id(e) not in found:
            b = boxes[id(e)]
            if max(b[2] - b[0], b[3] - b[1]) < 0.15 and any(inside(b, g) for g in glyphs):
                found.add(id(e))
    return found


# ---- new parts ----------------------------------------------------------------------------------------------------
def part_polygon(path_to_dxf):
    """A shapely polygon (outer outline with its holes), in cm, from a gripper DXF file written in mm."""
    loops = [[(x / 10.0, y / 10.0) for x, y in loop] for loop in gripper_sheet.outlines(path_to_dxf)]
    polys = sorted((Polygon(loop) for loop in loops), key=lambda p: -p.area)
    outer = polys[0]
    holes = [p for p in polys[1:] if outer.contains(p)]
    return Polygon(outer.exterior, [h.exterior for h in holes])


def text_polygons(text, height):
    """Outlines of `text` as closed polylines (a font's glyph outlines, so any laser software can engrave them)."""
    tp = TextPath((0, 0), text, size=height * 1.37, prop=FontProperties(family="DejaVu Sans"))   # digits are about 0.73 of size
    return [[(x, y) for x, y in poly] for poly in tp.to_polygons() if len(poly) > 2]


def place(poly, free, region, angles=range(0, 360, 10), step=0.2):
    """Where `poly` (a part) fits in `free` (shapely, prepared) within `region` (minx, miny, maxx, maxy), or None."""
    for angle in angles:
        turned = affinity.rotate(poly, angle, origin=(0, 0))
        x0, y0, x1, y1 = turned.bounds
        w, h = x1 - x0, y1 - y0
        y = region[1]
        while y + h <= region[3]:
            x = region[0]
            while x + w <= region[2]:
                moved = affinity.translate(turned, x - x0, y - y0)
                if free.contains(moved):
                    return moved, angle
                x += step
            y += step
    return None


def add_polygon(msp, poly, layer):
    for ring in [poly.exterior, *poly.interiors]:
        msp.add_lwpolyline(list(ring.coords)[:-1], close=True, dxfattribs={"layer": layer})


def add_label(msp, text, poly, rotation_hint=0.0):
    """The number inside the part where there is room, else just beside it."""
    from shapely import maximum_inscribed_circle
    circle = maximum_inscribed_circle(poly)
    cx, cy = circle.coords[0]
    radius = circle.length
    glyphs = text_polygons(text, LABEL_H)
    gx0 = min(p[0] for g in glyphs for p in g)
    gx1 = max(p[0] for g in glyphs for p in g)
    gy0 = min(p[1] for g in glyphs for p in g)
    gy1 = max(p[1] for g in glyphs for p in g)
    w, h = gx1 - gx0, gy1 - gy0
    if radius < math.hypot(w, h) / 2 + 0.05:                      # no room inside: put it to the right of the part
        cx, cy = poly.bounds[2] + 0.15 + w / 2, (poly.bounds[1] + poly.bounds[3]) / 2
    for g in glyphs:
        pts = [(cx + x - (gx0 + gx1) / 2, cy + y - (gy0 + gy1) / 2) for x, y in g]
        msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "LABELS_ENGRAVE"})


# ---- the sheet ----------------------------------------------------------------------------------------------------
def build(out_path=OUT):
    doc = ezdxf.readfile(SOURCE)
    msp = doc.modelspace()
    for name, color in LAYERS.items():
        if name not in doc.layers:
            doc.layers.add(name, color=color)

    # 1. numbers and text to their own layer
    labels = label_entities(msp)
    # 2. the old gripper gears go (outline, holes and numbers inside them)
    old = []
    for e in list(msp):
        if any(inside(extents(e), g, tol=0.03) for g in OLD_GEARS):
            old.append(e)
    # the small jaws 27 and 28: the two big toothed outlines next to the gears
    small_jaws = [e for e in msp if e.dxftype() == "SPLINE" and len(e.control_points) in (1432, 1384)]
    assert len(small_jaws) == 2, small_jaws
    for e in old:
        labels.discard(id(e))
        msp.delete_entity(e)
    for e in msp:
        if id(e) in labels:
            e.dxf.layer = "LABELS_ENGRAVE"
        elif e.dxftype() == "LWPOLYLINE" and bbox.extents([e]).size.x > 29:
            e.dxf.layer = "SHEET_FRAME"
        else:
            e.dxf.layer = "CUT"
    for e in small_jaws:
        e.dxf.layer = "CUT_SMALL_JAWS"
        # holes of the jaws are separate entities: those inside a jaw's box follow it
        jb = extents(e)
        for h in msp:
            if h.dxf.layer == "CUT" and inside(extents(h), jb):
                h.dxf.layer = "CUT_SMALL_JAWS"

    # 3. obstacles for placing: every remaining cut outline, filled, grown by the gap
    shapes = []
    for e in msp:
        if e.dxf.layer in ("LABELS_ENGRAVE", "SHEET_FRAME"):
            continue
        pts = [(v.x, v.y) for v in ezpath.make_path(e).flattening(0.01)]
        if len(pts) > 2:
            shapes.append(Polygon(pts).buffer(0))
    frame = box(FRAME[0] + 0.3, FRAME[1] + 0.3, FRAME[2] - 0.3, FRAME[3] - 0.3)
    free_area = frame.difference(unary_union(shapes).buffer(GAP)).simplify(0.005)
    free = prep(free_area)
    zone = (-14.0, -20.4, 1.0, -0.9)

    new_parts = (("26", GEARS / "jaw_gear.dxf"), ("30", GEARS / "pinion_lower.dxf"), ("29", GEARS / "pinion_upper.dxf"))
    placed = {}
    for name, file in new_parts:
        poly = part_polygon(file).simplify(0.002)
        found = place(poly, free, zone) or place(poly, free, FRAME, angles=range(0, 360, 15), step=0.25)
        if not found:
            raise SystemExit(f"no room on the sheet for part {name}")
        moved, angle = found
        placed[name] = (moved, angle)
        free_area = free_area.difference(moved.buffer(GAP))
        free = prep(free_area)
        full = part_polygon(file)                                           # the unsimplified outline, same place
        full = affinity.translate(affinity.rotate(full, angle, origin=(0, 0)),
                                  moved.bounds[0] - affinity.rotate(poly, angle, origin=(0, 0)).bounds[0],
                                  moved.bounds[1] - affinity.rotate(poly, angle, origin=(0, 0)).bounds[1])
        add_polygon(msp, full, "CUT")
        add_label(msp, name, full)

    # 4. second sheet: the long jaws
    dy = SHEET2_DY
    frame2 = [(FRAME[0], FRAME[1] + dy), (FRAME[2], FRAME[1] + dy), (FRAME[2], FRAME[3] + dy), (FRAME[0], FRAME[3] + dy)]
    msp.add_lwpolyline(frame2, close=True, dxfattribs={"layer": "SHEET_FRAME"})
    cursor_y = FRAME[3] + dy - 3.0
    for name, file in (("27", JAWS / "jaw_4to8cm_27.dxf"), ("28", JAWS / "jaw_4to8cm_28.dxf")):
        poly = part_polygon(file)
        x0, y0, x1, y1 = poly.bounds
        moved = affinity.translate(poly, FRAME[0] + 2.0 - x0, cursor_y - y1)
        add_polygon(msp, moved, "CUT_LONG_JAWS")
        add_label(msp, name + "L", moved)
        cursor_y -= (y1 - y0) + 1.0
    for text, x, y in (("SHEET 2: LONG JAWS 4 TO 8 CM (USE INSTEAD OF THE SMALL JAWS 27 AND 28)", FRAME[0], FRAME[3] + dy + 0.4),):
        glyphs = text_polygons(text, 0.45)
        for g in glyphs:
            msp.add_lwpolyline([(x + px, y + py) for px, py in g], close=True, dxfattribs={"layer": "LABELS_ENGRAVE"})

    doc.header["$INSUNITS"] = 5                                             # centimetres, as in the original
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(out_path)
    return out_path, placed, len(labels)


def preview(dxf_path, png_path, y_range, dpi=170, show_labels=True):
    """A picture of one sheet (y_range = its lowest and highest y): cuts black, numbers blue, guide grey."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    doc = ezdxf.readfile(dxf_path)
    fig = plt.figure(figsize=(16, 16 * (y_range[1] - y_range[0] + 1.5) / 31.5), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    style = {"CUT": ("black", 0.6), "CUT_SMALL_JAWS": ("black", 0.6), "CUT_LONG_JAWS": ("#c2410c", 0.8),
             "SHEET_FRAME": ("#a1a1aa", 0.5), "LABELS_ENGRAVE": ("#2563eb", 0.8)}
    for e in doc.modelspace():
        layer = e.dxf.layer
        if layer not in style or (layer == "LABELS_ENGRAVE" and not show_labels):
            continue
        pts = [(v.x, v.y) for v in ezpath.make_path(e).flattening(0.01)]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=style[layer][0], lw=style[layer][1])
    ax.set_xlim(FRAME[0] - 0.7, FRAME[2] + 0.7)
    ax.set_ylim(y_range[0] - 0.7, y_range[1] + 0.8)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.savefig(png_path, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    path, placed, n = build()
    preview(path, OUT_DIR / "sheet1-preview.png", (FRAME[1], FRAME[3]))
    preview(path, OUT_DIR / "sheet2-long-jaws-preview.png", (FRAME[1] + SHEET2_DY, FRAME[3] + SHEET2_DY))
    print(f"wrote {path}: {n} label shapes moved off the cut layer")
    for name, (poly, angle) in placed.items():
        print(f"  part {name}: turned {angle} deg, at x {poly.bounds[0]:.2f} y {poly.bounds[1]:.2f} cm")
