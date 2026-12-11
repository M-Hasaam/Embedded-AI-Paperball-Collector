"""Builds the full MeArm laser sheets with the MG996R plates and the new gripper, one sheet per jaw size.

Starts from MG996R/MeArmV1.0-MG996R.dxf and
  * takes every part number, the licence text and the 300 x 200 mm guide off the file (the cut files hold cuts only;
    a numbered picture of each sheet is written next to them);
  * replaces the old gripper gears (parts 26, 29, 30) with the 2.5:1 gears from ../gripper/gears/files;
  * "small jaws": keeps the original jaws 27 and 28;
    "long jaws": takes them out and puts the long 4 to 8 cm jaws from ../gripper/jaws/files in their place.

Run:  python build_sheet.py     (needs ezdxf, shapely, matplotlib, numpy, opencv-python-headless)
Everything is on one layer, CUT, in centimetres (like the original MeArm file).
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
JAWS, GEARS = DOCS / "gripper" / "jaws" / "files", DOCS / "gripper" / "gears" / "files"
sys.path.insert(0, str(DOCS / "gripper" / "cut-sheet"))
import sheet as gripper_sheet          # noqa: E402  (reads the outlines of the gripper DXF files)

FRAME = (-23.96322, -20.71493, 6.03678, -0.71493)              # the 300 x 200 mm guide rectangle (cm)
PLATE_TEXT = (-3.95, -15.1, -1.1, -7.5)                        # "Based on the MeArm.io CC-BY-SA" cut into the base plate
OLD_GEARS = ((-9.23, -3.41, -6.62, -0.90),                      # part 29
             (-7.65, -4.38, -4.36, -1.86),                      # part 30
             (-11.94, -17.39, -8.95, -14.12))                   # part 26
GAP = 0.10                                                      # cm kept between parts
LABEL_H = 0.22                                                  # height of the numbers added for new parts, cm
LAYERS = {"CUT": 1, "SHEET_FRAME": 8, "LABELS_ENGRAVE": 5}          # the last two only in the picture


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


def add_label(msp, text, poly, avoid=None):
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
    if radius < math.hypot(w, h) / 2 + 0.05:                      # no room inside: beside the part, where nothing is
        x0, y0, x1, y1 = poly.bounds
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        for cx, cy in ((x1 + 0.15 + w / 2, my), (x0 - 0.15 - w / 2, my), (mx, y1 + 0.15 + h / 2), (mx, y0 - 0.15 - h / 2)):
            if avoid is None or not avoid.intersects(box(cx - w / 2 - 0.05, cy - h / 2 - 0.05, cx + w / 2 + 0.05, cy + h / 2 + 0.05)):
                break
    for g in glyphs:
        pts = [(cx + x - (gx0 + gx1) / 2, cy + y - (gy0 + gy1) / 2) for x, y in g]
        msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "LABELS_ENGRAVE"})


# ---- the sheet ----------------------------------------------------------------------------------------------------
RES = 0.05                                                      # cm per pixel when searching for room


def _raster(poly, ox, oy, w, h):
    import cv2
    import numpy as np
    mask = np.zeros((h, w), np.uint8)
    for p in ([poly] if poly.geom_type == "Polygon" else list(poly.geoms)):
        cv2.fillPoly(mask, [np.array([((x - ox) / RES, (y - oy) / RES) for x, y in p.exterior.coords], np.int32)], 1)
    return mask


def place_raster(poly, occupied):
    """Finds room for `poly` among the free pixels of the sheet (the sheet minus `occupied`, grown by GAP).
    Returns the part moved and turned to a free place, and the angle, or None. Parts may be turned in 2 degree steps."""
    import cv2
    X0, Y0, X1, Y1 = FRAME
    w, h = int((X1 - X0) / RES), int((Y1 - Y0) / RES)
    free = 1 - _raster(occupied.buffer(GAP + 0.02), X0, Y0, w, h)
    edge = int(0.3 / RES)
    free[:edge, :] = free[-edge:, :] = free[:, :edge] = free[:, -edge:] = 0
    for angle in range(0, 360, 2):
        turned = affinity.rotate(poly, angle, origin=(0, 0))
        x0, y0, x1, y1 = turned.bounds
        kw, kh = int((x1 - x0) / RES) + 2, int((y1 - y0) / RES) + 2
        fits = cv2.erode(free, _raster(turned, x0, y0, kw, kh))
        ys, xs = fits.nonzero()
        for y, x in zip(ys, xs):
            moved = affinity.translate(turned, X0 + (x - kw // 2) * RES - x0, Y0 + (y - kh // 2) * RES - y0)
            if moved.distance(occupied) >= GAP and box(*FRAME).buffer(-0.25).contains(moved):
                return moved, angle
    return None


def candidates(poly, occupied, step=3, cap=60, rng=None):
    """Several places (and turns) where `poly` fits among the free pixels, chosen at random from all of them."""
    import cv2
    X0, Y0, X1, Y1 = FRAME
    w, h = int((X1 - X0) / RES), int((Y1 - Y0) / RES)
    free = 1 - _raster(occupied.buffer(GAP + 0.02), X0, Y0, w, h)
    edge = int(0.3 / RES)
    free[:edge, :] = free[-edge:, :] = free[:, :edge] = free[:, -edge:] = 0
    found = []
    for angle in range(0, 360, step):
        turned = affinity.rotate(poly, angle, origin=(0, 0))
        x0, y0, x1, y1 = turned.bounds
        kw, kh = int((x1 - x0) / RES) + 2, int((y1 - y0) / RES) + 2
        ys, xs = cv2.erode(free, _raster(turned, x0, y0, kw, kh)).nonzero()
        order = list(range(len(xs)))
        rng.shuffle(order)
        for i in order[:cap]:
            moved = affinity.translate(turned, X0 + (xs[i] - kw // 2) * RES - x0, Y0 + (ys[i] - kh // 2) * RES - y0)
            if moved.distance(occupied) >= GAP and box(*FRAME).buffer(-0.25).contains(moved):
                found.append((moved, angle))
    return found


def place_long_jaws(occupied, gear_files):
    """Room for both long jaws and then the three gear pieces: jaw 28 is tried in many places until jaw 27 and the
    gears fit as well. Returns {name: (shape, turn)} or None."""
    import random
    rng = random.Random(1)                                                  # the same sheet every time
    jaw27, jaw28 = (part_polygon(JAWS / f"jaw_4to8cm_{n}.dxf") for n in (27, 28))
    for shape28, turn28 in candidates(jaw28, occupied, rng=rng):
        after28 = unary_union([occupied, shape28])
        for shape27, turn27 in candidates(jaw27, after28, step=5, cap=5, rng=rng)[:5]:
            now, placed = unary_union([after28, shape27]), {"27": (shape27, turn27), "28": (shape28, turn28)}
            for name, file in gear_files:
                found = place_raster(part_polygon(file), now)
                if not found:
                    break
                placed[name] = found
                now = unary_union([now, found[0]])
            else:
                return placed
    return None


def build(out_path, jaws="long", labels=False):
    """Writes one sheet with the "long" or "small" jaws. With labels=True the numbers and the 300 x 200 mm guide are kept
    too (for the picture)."""
    doc = ezdxf.readfile(SOURCE)
    msp = doc.modelspace()
    for name, color in LAYERS.items():
        if name not in doc.layers:
            doc.layers.add(name, color=color)

    # 1. numbers and text found, then the old gripper gears removed (outline, holes and numbers inside them)
    label_ids = label_entities(msp)
    old = [e for e in msp if any(inside(extents(e), g, tol=0.03) for g in OLD_GEARS)]
    small_jaws = [e for e in msp if e.dxftype() == "SPLINE" and len(e.control_points) in (1432, 1384)]
    assert len(small_jaws) == 2, small_jaws
    for e in old:
        label_ids.discard(id(e))
        msp.delete_entity(e)
    for e in msp:
        if id(e) in label_ids:
            e.dxf.layer = "LABELS_ENGRAVE"
        elif e.dxftype() == "LWPOLYLINE" and bbox.extents([e]).size.x > 29:
            e.dxf.layer = "SHEET_FRAME"
        else:
            e.dxf.layer = "CUT"
    if jaws == "long":                                                      # the small jaws and their holes go
        for e in small_jaws:
            jb = extents(e)
            for h in [h for h in msp if h is not e and inside(extents(h), jb)]:   # holes and the old number 27 / 28
                label_ids.discard(id(h))
                msp.delete_entity(h)
            label_ids.discard(id(e))
            msp.delete_entity(e)

    # 2. what is on the sheet now, as one shape
    shapes = []
    for e in msp:
        if e.dxf.layer in ("LABELS_ENGRAVE", "SHEET_FRAME"):
            continue
        pts = [(v.x, v.y) for v in ezpath.make_path(e).flattening(0.01)]
        if len(pts) > 2:
            shapes.append(Polygon(pts).buffer(0))
    occupied = unary_union(shapes)

    # 3. the long jaws first (the biggest), then the three pieces of the new gears
    new_parts = [("26", GEARS / "jaw_gear.dxf"), ("30", GEARS / "pinion_lower.dxf"), ("29", GEARS / "pinion_upper.dxf")]
    if jaws == "long":
        new_parts = [("27", JAWS / "jaw_4to8cm_27.dxf"), ("28", JAWS / "jaw_4to8cm_28.dxf")] + new_parts
    placed = {}
    if jaws == "long":
        placed = place_long_jaws(occupied, new_parts[2:])
        if not placed:
            raise SystemExit("no room on the sheet for the long jaws")
        new_parts = []
        occupied = unary_union([occupied] + [moved for moved, _ in placed.values()])
        for name, (moved, angle) in placed.items():
            add_polygon(msp, moved, "CUT")
            if labels:
                add_label(msp, name, moved, occupied.difference(moved.buffer(0.01)))
    for name, file in new_parts:
        found = place_raster(part_polygon(file), occupied)
        if not found:
            raise SystemExit(f"no room on the sheet for part {name}")
        moved, angle = found
        placed[name] = (moved, angle)
        occupied = unary_union([occupied, moved])
        add_polygon(msp, moved, "CUT")
        if labels:
            add_label(msp, name, moved, occupied.difference(moved.buffer(0.01)))

    if not labels:                                                          # the cut file: nothing but cuts
        for e in list(msp):
            if e.dxf.layer in ("LABELS_ENGRAVE", "SHEET_FRAME"):
                msp.delete_entity(e)
        for name in ("LABELS_ENGRAVE", "SHEET_FRAME"):
            doc.layers.remove(name)
    doc.header["$INSUNITS"] = 5                                             # centimetres, as in the original
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(out_path)
    return out_path, placed, len(label_ids)


def preview(dxf_path, png_path, y_range, dpi=170, show_labels=True):
    """A picture of one sheet (y_range = its lowest and highest y): cuts black, numbers blue, guide grey."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    doc = ezdxf.readfile(dxf_path)
    fig = plt.figure(figsize=(16, 16 * (y_range[1] - y_range[0] + 1.5) / 31.5), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    style = {"CUT": ("black", 0.6),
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


def output_names(jaws):
    return (OUT_DIR / f"MeArmV1.0-MG996R-newclaw-{jaws}-jaws.dxf", OUT_DIR / f"MeArmV1.0-MG996R-newclaw-{jaws}-jaws-numbered.png")


if __name__ == "__main__":
    import tempfile
    for size in ("long", "small"):
        dxf, png = output_names(size)
        with tempfile.TemporaryDirectory() as tmp:
            labelled, _, _ = build(Path(tmp) / "labelled.dxf", jaws=size, labels=True)
            preview(labelled, png, (FRAME[1], FRAME[3]), dpi=200)
        path, placed, n = build(dxf, jaws=size)
        print(f"wrote {path.name} (cuts only; {n} number/text shapes left out) and {png.name}")
        for name, (poly, angle) in placed.items():
            print(f"  new part {name}: turned {angle} deg, at x {poly.bounds[0]:.2f} y {poly.bounds[1]:.2f} cm")
