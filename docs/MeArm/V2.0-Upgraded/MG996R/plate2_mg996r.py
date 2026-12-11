"""Plate 2 (the diamond with the servo opening, the base-rotation servo) redrawn for an MG996R servo.

What changes, what stays (all numbers in mm, the DXF is in cm):
  stays   the diamond outline (57.9 mm square, turned 45 degrees)
  goes    the MG90 opening (23.0 x 12.2 mm) and its two screw holes
  new     one 41.4 x 20.4 mm opening (as in plates 12 and 4) and four 2.65 mm screw holes, 49.5 x 10 mm apart (datasheet)
  moved   the four corner holes of plate 2 and the four matching holes of the base plate: exactly 35 mm from the centre
          (they meet when plate 2 is turned 45 degrees)

The MG996R is too long to lie along a side of the diamond (2.8 mm of plate would be left at the ears), so it lies along
a diagonal, centred on the diamond.

Its output shaft is not in the middle of the body (SHAFT_OFFSET from the middle), but the arm must still turn about the
same axis as before (PIVOT, where the MG90 shaft was). So the whole diamond, with everything on it and the base plate's
hole for it, is moved by SHAFT_OFFSET, away from the shaft end, until the shaft stands on PIVOT. The servo is
mounted with its shaft end toward the top of the sheet (AXIS = 90): there is room below the diamond in the base plate,
but only 1.7 mm above it.

    python plate2_mg996r.py            # redraws plate 2 in ../MeArmV2.0.dxf, writes MeArm-MG996R-plates-1-and-2.dxf
                                       # (the base plate and plate 2 in it) and the picture
"""
import math
from pathlib import Path

import ezdxf
from ezdxf import path as ezpath
from shapely import affinity
from shapely.geometry import Point, Polygon, box

HERE = Path(__file__).resolve().parent
SHEET = HERE.parent / "MeArmV2.0.dxf"
PLATE_ONLY = HERE / "MeArm-MG996R-plates-1-and-2.dxf"
PICTURE = HERE / "MeArm-MG996R-plate-2.png"

PIVOT = (0.609, -5.418)                         # cm: the arm axis = where the MG90 output shaft was (centre of the old diamond)
SHAFT_OFFSET = 0.0                              # cm: output shaft to the middle of the MG996R body, along its length (datasheet drawing: 9 to 10 mm, measure yours)
AXIS = 90                                       # degrees: direction from the middle of the body to the shaft (90 = toward the top of the sheet)
OPENING = (4.14, 2.04)                          # cm: 41.4 x 20.4 mm, the same opening as plates 12 and 4 (the long side lies along AXIS)
HOLE_R = 0.1325                                 # cm: 2.65 mm screw holes, as in plates 12 and 4
HOLE_SPACING = (4.95, 1.0)                      # cm: 49.5 x 10 mm between the screw holes (datasheet)
POST_RADIUS, POST_R = 3.5, 0.1321               # corner holes of plate 2: 35 mm from the centre, 2.64 mm holes
BASE_R = 0.1482                                 # the matching holes in the base plate: 3.0 mm
BODY = (4.07, 1.97)                             # cm: the servo body 40.7 x 19.7 mm
EARS = 5.36                                     # cm: over the mounting ears (datasheet 53.6 mm)


def plate_centre():
    """Where the centre of the diamond goes, so that the shaft ends up on PIVOT."""
    a = math.radians(AXIS)
    return (PIVOT[0] - SHAFT_OFFSET * math.cos(a), PIVOT[1] - SHAFT_OFFSET * math.sin(a))


def outline(entity):
    return Polygon([(v.x, v.y) for v in ezpath.make_path(entity).flattening(0.005)]).buffer(0)


def shape_of(e):
    if e.dxftype() == "CIRCLE":
        return Point(e.dxf.center.x, e.dxf.center.y).buffer(e.dxf.radius, 32)
    return outline(e)


def find_plate_2(msp):
    """The diamond (area 33.45 cm2, near PIVOT, wherever it was moved to) and every shape inside it.
    Returns (diamond entity, diamond polygon, [(entity, polygon)])."""
    shapes = []
    for e in msp:
        if e.dxftype() in ("CIRCLE", "SPLINE", "LWPOLYLINE"):
            poly = shape_of(e)
            if not poly.is_empty:
                shapes.append((e, poly))
    diamond = [(e, p) for e, p in shapes if 33 < p.area < 34 and p.centroid.distance(Point(PIVOT)) < 1.5]
    assert len(diamond) == 1, "plate 2 not found"
    d_entity, d_poly = diamond[0]
    inner = [(e, p) for e, p in shapes if e is not d_entity and d_poly.buffer(0.001).contains(p)]
    return d_entity, d_poly, inner


def at(centre, u, v):
    a = math.radians(AXIS)
    return (centre[0] + u * math.cos(a) - v * math.sin(a), centre[1] + u * math.sin(a) + v * math.cos(a))


def new_features(centre=None):
    """The opening (4 corners) and the four screw hole centres, in cm on the sheet (the long side along AXIS)."""
    centre = centre or plate_centre()
    w, h = OPENING[0] / 2, OPENING[1] / 2
    corners = [at(centre, -w, -h), at(centre, w, -h), at(centre, w, h), at(centre, -w, h)]
    holes = [at(centre, sx * HOLE_SPACING[0] / 2, sy * HOLE_SPACING[1] / 2) for sx in (-1, 1) for sy in (-1, 1)]
    return corners, holes


def corner_holes(centre=None):
    """Plate 2: four holes on the diagonals of the diamond. Base plate: four holes on the 45 degree lines (they meet when plate 2 is turned 45 degrees)."""
    centre = centre or plate_centre()
    plate2 = [(centre[0] + POST_RADIUS * dx, centre[1] + POST_RADIUS * dy) for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    k = POST_RADIUS / math.sqrt(2)
    base = [(centre[0] + k * sx, centre[1] + k * sy) for sx in (-1, 1) for sy in (-1, 1)]
    return plate2, base


def redraw(msp):
    """Takes the MG90 opening and all the old holes out of plate 2, moves the diamond so that the MG996R shaft stands on PIVOT, and
    puts the MG996R opening and holes and the symmetric corner holes (plate 2 and base plate) in. Safe to run twice."""
    d_entity, d_poly, inner = find_plate_2(msp)
    layer = d_entity.dxf.layer
    old = d_poly.centroid
    for e, p in inner:
        msp.delete_entity(e)
    # the old base plate holes: small closed shapes outside the diamond, 30 to 40 mm from its old centre, on the 45 degree lines
    for e in list(msp):
        if e.dxftype() in ("SPLINE", "CIRCLE") and e.dxf.layer == layer:
            poly = shape_of(e)
            if poly.is_empty or poly.area >= 0.1 or d_poly.contains(poly) or not 0.12 < math.sqrt(poly.area / math.pi) < 0.17:
                continue
            r = poly.centroid.distance(old)
            angle = math.degrees(math.atan2(poly.centroid.y - old.y, poly.centroid.x - old.x)) % 90
            if 3.0 < r < 4.0 and abs(angle - 45) < 8 and poly.distance(d_poly) < 0.8:      # on the 45 degree lines only
                msp.delete_entity(e)
    centre = plate_centre()
    dx, dy = centre[0] - old.x, centre[1] - old.y
    d_entity.translate(dx, dy, 0)
    attribs = {"layer": layer, "lineweight": 9, "color": 256}
    plate2, base = corner_holes(centre)
    for q in plate2:
        msp.add_circle(q, POST_R, dxfattribs=attribs)
    for q in base:
        msp.add_circle(q, BASE_R, dxfattribs=attribs)
    corners, holes = new_features(centre)
    msp.add_lwpolyline(corners, close=True, dxfattribs=attribs)
    for x, y in holes:
        msp.add_circle((x, y), HOLE_R, dxfattribs=attribs)
    return affinity.translate(d_poly, dx, dy)


def checks(msp):
    """Measured clearances (mm) on a drawing that is already redrawn."""
    d_entity, d_poly, inner = find_plate_2(msp)
    centre = (d_poly.centroid.x, d_poly.centroid.y)
    corners, holes = new_features(centre)
    opening = Polygon(corners)
    base_plate = [outline(e) for e in msp if e.dxftype() == "SPLINE" and 130 < outline(e).area < 140 and outline(e).contains(d_poly)][0]
    plate2_holes, base_holes = corner_holes(centre)
    base_discs = [Point(q).buffer(BASE_R) for q in base_holes]
    others = []
    for e in msp:
        if e.dxftype() in ("SPLINE", "CIRCLE"):
            poly = shape_of(e)
            if (not poly.is_empty and poly.area < 0.1 and base_plate.contains(poly) and not d_poly.contains(poly)
                    and all(poly.distance(b) > 1e-6 for b in base_discs)):
                others.append(poly)
    sx, sy = at(centre, SHAFT_OFFSET, 0)
    return {
        "shaft to the arm axis": round(math.dist((sx, sy), PIVOT) * 10, 2),
        "opening corners to the edge": round(d_poly.exterior.distance(opening) * 10, 1),
        "screw holes to the edge": round(min(d_poly.exterior.distance(Point(h).buffer(HOLE_R)) for h in holes) * 10, 1),
        "screw holes to the opening": round(min(opening.distance(Point(h).buffer(HOLE_R)) for h in holes) * 10, 1),
        "diamond to the base plate edge": round(d_poly.exterior.distance(base_plate.exterior) * 10, 1),
        "diamond to the other base holes": round(min(d_poly.distance(o) for o in others) * 10, 1),
        "new base holes to the other holes": round(min(b.distance(o) for b in base_discs for o in others) * 10, 1),
    }


def picture(before_dxf, after_dxf, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(13, 7.6), dpi=150)
    centres = []
    old_poly = None
    for ax, (dxf, title) in zip(axes, ((before_dxf, "before: MG90 opening"), (after_dxf, "after: MG996R opening, shaft on the same axis"))):
        msp = ezdxf.readfile(dxf).modelspace()
        _, d_poly, inner = find_plate_2(msp)
        centres.append((d_poly.centroid.x, d_poly.centroid.y))
        if old_poly is None:
            old_poly = d_poly
        x, y = d_poly.exterior.xy
        ax.plot([v * 10 for v in x], [v * 10 for v in y], color="black", lw=1.2)
        for e, p in inner:
            if p.area < 0.01:                                              # leftovers of the part number
                continue
            px, py = p.exterior.xy
            ax.plot([v * 10 for v in px], [v * 10 for v in py], color="black", lw=1.0)
        ax.set_title(title, fontsize=13)
        ax.set_aspect("equal")
        ax.axis("off")
    # where the diamond was, and the arm axis
    ox, oy = old_poly.exterior.xy
    axes[1].plot([v * 10 for v in ox], [v * 10 for v in oy], color="#9ca3af", lw=0.8, ls=":", label="old plate position")
    for ax in axes:
        ax.plot([PIVOT[0] * 10], [PIVOT[1] * 10], marker="+", color="black", ms=14, mew=1.5, ls="", label="arm axis")

    # the servos drawn on the plates: body (blue), mounting ears (red), output shaft (green)
    def servo(ax, centre, angle, body, ears, shaft_u, label):
        for (w, h), colour, lab in ((body, "#2563eb", label),) + (((ears, "#dc2626", "mounting ears"),) if ears else ()):
            rect = affinity.rotate(box(centre[0] - w / 2, centre[1] - h / 2, centre[0] + w / 2, centre[1] + h / 2), angle, origin=centre)
            rx, ry = rect.exterior.xy
            ax.plot([v * 10 for v in rx], [v * 10 for v in ry], color=colour, lw=1.0, ls="--", label=lab)
        sx = centre[0] + shaft_u * math.cos(math.radians(angle))
        sy = centre[1] + shaft_u * math.sin(math.radians(angle))
        ax.add_patch(plt.Circle((sx * 10, sy * 10), 3.0, color="#16a34a", alpha=0.85, label="output shaft"))
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=4, fontsize=9, frameon=False)
    # before: the MG90 sits in its own opening (23.0 x 12.2 mm, body 22.8 x 12.2), shaft at the plate centre
    _, _, inner_before = find_plate_2(ezdxf.readfile(before_dxf).modelspace())
    opening = max(inner_before, key=lambda t: t[1].area)[1]
    rect = list(opening.minimum_rotated_rectangle.exterior.coords)
    side = [(math.dist(rect[i], rect[i + 1]), math.degrees(math.atan2(rect[i + 1][1] - rect[i][1], rect[i + 1][0] - rect[i][0]))) for i in range(2)]
    long_angle = max(side)[1]
    c = opening.centroid
    # MG90: body 22.8 x 12.2, shaft 5.9 mm from the body centre toward the plate centre (its two old screw holes are not drawn as ears)
    toward = math.atan2(PIVOT[1] - c.y, PIVOT[0] - c.x)
    sign = 1 if math.cos(toward - math.radians(long_angle)) > 0 else -1
    servo(axes[0], (c.x, c.y), long_angle, (2.28, 1.22), None, sign * 0.59, "MG90 body 22.8 x 12.2")
    # after: the MG996R, shaft SHAFT_OFFSET from the middle of the body, standing on the arm axis
    servo(axes[1], centres[1], AXIS, BODY, (EARS, 0.3), SHAFT_OFFSET, "MG996R body 40.7 x 19.7")
    for ax, cc in zip(axes, centres):
        ax.set_xlim(cc[0] * 10 - 48, cc[0] * 10 + 48)
        ax.set_ylim(cc[1] * 10 - 43, cc[1] * 10 + 43)
    m = checks(ezdxf.readfile(after_dxf).modelspace())
    fig.text(0.5, 0.025, f"shaft to arm axis {m['shaft to the arm axis']} mm   |   opening to the edge {m['opening corners to the edge']} mm   |   "
             f"screw holes to the edge {m['screw holes to the edge']} mm   |   diamond to the base plate edge {m['diamond to the base plate edge']} mm", ha="center", fontsize=10)
    fig.tight_layout(rect=(0, 0.06, 1, 0.97))
    fig.savefig(png, facecolor="white")
    plt.close(fig)


def main():
    import shutil
    import tempfile
    doc = ezdxf.readfile(SHEET)
    with tempfile.TemporaryDirectory() as tmp:
        before = Path(tmp) / "before.dxf"
        original = HERE.parent.parent / "V1.0-Original" / "MeArmV1.0.dxf"
        shutil.copy(original, before)
        redraw(doc.modelspace())
        doc.saveas(SHEET)
        # the two changed plates alone in their own file: the base plate (part 1) and plate 2 in its opening
        alone = ezdxf.readfile(SHEET)
        msp = alone.modelspace()
        d_entity, d_poly, inner = find_plate_2(msp)
        base = [e for e in msp if e.dxftype() == "SPLINE" and 130 < outline(e).area < 140 and outline(e).contains(d_poly)]
        assert len(base) == 1, "base plate not found"
        base_poly = outline(base[0]).buffer(0.002)
        keep = {id(base[0])}
        for e in msp:
            if e.dxftype() in ("SPLINE", "CIRCLE", "LWPOLYLINE"):
                poly = shape_of(e)
                if not poly.is_empty and base_poly.contains(poly):
                    keep.add(id(e))
        for e in list(msp):
            if id(e) not in keep:
                msp.delete_entity(e)
        alone.saveas(PLATE_ONLY)
        picture(before, PLATE_ONLY, PICTURE)
    print("plate 2 redrawn, measured (mm):", checks(ezdxf.readfile(SHEET).modelspace()))


if __name__ == "__main__":
    main()
