"""Plate 2 (the diamond with the servo opening, the base-rotation servo) redrawn for an MG996R servo.

What changes, what stays (all numbers in mm, the DXF is in cm):
  stays   the diamond outline (57.9 mm square, turned 45 degrees) and its four corner holes (2.6 mm, 35 mm from the centre)
  goes    the MG90 opening (23.0 x 12.2 mm) and its two screw holes
  new     one 41.4 x 20.4 mm opening (as in plates 12 and 4) and four 2.65 mm screw holes, 49.5 x 10 mm apart (datasheet)

The MG996R is too long to keep the old direction (along a side of the diamond it would leave 2.8 mm of plate at the
ears), so the opening is turned onto the long diagonal of the diamond, centred on the plate centre.

    python plate2_mg996r.py            # redraws plate 2 in ../MeArmV2.0.dxf, writes MeArm-MG996R-plates-1-and-2.dxf (the base plate with its four new holes, and plate 2 in it) and the picture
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

CENTRE = (0.609, -5.418)                        # the centre of the diamond (cm), measured from the original drawing
OPENING = (4.14, 2.04)                          # cm: 41.4 x 20.4 mm, the same opening as plates 12 and 4
HOLE_R = 0.1325                                 # cm: 2.65 mm screw holes, as in plates 12 and 4
HOLE_SPACING = (4.95, 1.0)                      # cm: 49.5 x 10 mm between the screw holes (datasheet)
# the four corner holes of the diamond, now exactly 35 mm from the centre on both diagonals (the original ones were 32.4 to 35.3 mm out),
# and the four matching holes in the base plate (plate 1), 35 mm from the centre too, on the 45 degree lines, 3.0 mm holes as before
POST_RADIUS, POST_R = 3.5, 0.1321
BASE_R = 0.1482
AXIS = 0                                        # degrees: the long side of the servo, along a diagonal of the diamond (horizontal on the sheet)
BODY = (4.07, 1.97)                             # cm: the servo body 40.7 x 19.7 mm
EARS = 5.36                                     # cm: over the mounting ears (datasheet 53.6 mm)


def outline(entity):
    return Polygon([(v.x, v.y) for v in ezpath.make_path(entity).flattening(0.005)]).buffer(0)


def find_plate_2(msp):
    """The diamond (area 33.45 cm2 around CENTRE) and every shape inside it. Returns (diamond entity, diamond polygon, [(entity, polygon)])."""
    shapes = []
    for e in msp:
        if e.dxftype() == "CIRCLE":
            poly = Point(e.dxf.center.x, e.dxf.center.y).buffer(e.dxf.radius, 32)
        elif e.dxftype() in ("SPLINE", "LWPOLYLINE"):
            poly = outline(e)
        else:
            continue
        if not poly.is_empty:
            shapes.append((e, poly))
    diamond = [(e, p) for e, p in shapes if 33 < p.area < 34 and p.centroid.distance(Point(CENTRE)) < 0.05]
    assert len(diamond) == 1, "plate 2 not found"
    d_entity, d_poly = diamond[0]
    inner = [(e, p) for e, p in shapes if e is not d_entity and d_poly.buffer(0.001).contains(p)]
    return d_entity, d_poly, inner


def new_features():
    """The opening (4 corners) and the four screw hole centres, in cm on the sheet."""
    c = AXIS
    def at(u, v):
        a = math.radians(c)
        return (CENTRE[0] + u * math.cos(a) - v * math.sin(a), CENTRE[1] + u * math.sin(a) + v * math.cos(a))
    w, h = OPENING[0] / 2, OPENING[1] / 2
    corners = [at(-w, -h), at(w, -h), at(w, h), at(-w, h)]
    holes = [at(sx * HOLE_SPACING[0] / 2, sy * HOLE_SPACING[1] / 2) for sx in (-1, 1) for sy in (-1, 1)]
    return corners, holes


def corner_holes():
    """Plate 2: four holes on the diagonals of the diamond. Base plate: four holes on the 45 degree lines (they meet when plate 2 is turned 45 degrees)."""
    plate2 = [(CENTRE[0] + POST_RADIUS * dx, CENTRE[1] + POST_RADIUS * dy) for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    k = POST_RADIUS / math.sqrt(2)
    base = [(CENTRE[0] + k * sx, CENTRE[1] + k * sy) for sx in (-1, 1) for sy in (-1, 1)]
    return plate2, base


def redraw(msp):
    """Takes the MG90 opening and all the old holes out of plate 2 and puts the MG996R ones and four symmetric corner holes in; also
    puts the four matching holes of the base plate on their symmetric places. Safe to run twice."""
    d_entity, d_poly, inner = find_plate_2(msp)
    layer = d_entity.dxf.layer
    for e, p in inner:
        msp.delete_entity(e)
    attribs = {"layer": layer, "lineweight": 9, "color": 256}
    plate2, base = corner_holes()
    for q in plate2:
        msp.add_circle(q, POST_R, dxfattribs=attribs)
    # the base plate holes: small closed shapes outside the diamond, 30 to 40 mm from its centre
    for e in list(msp):
        if e.dxftype() in ("SPLINE", "CIRCLE") and e.dxf.layer == layer:
            poly = outline(e) if e.dxftype() == "SPLINE" else Point(e.dxf.center.x, e.dxf.center.y).buffer(e.dxf.radius, 32)
            if (not poly.is_empty and poly.area < 0.1 and 3.0 < poly.centroid.distance(Point(CENTRE)) < 4.0
                    and not d_poly.contains(poly) and 0.12 < math.sqrt(poly.area / math.pi) < 0.17 and poly.distance(d_poly) < 0.8):
                msp.delete_entity(e)
    for q in base:
        msp.add_circle(q, BASE_R, dxfattribs=attribs)
    corners, holes = new_features()
    msp.add_lwpolyline(corners, close=True, dxfattribs=attribs)
    for x, y in holes:
        msp.add_circle((x, y), HOLE_R, dxfattribs=attribs)
    return d_poly


def margins(diamond):
    corners, holes = new_features()
    opening = Polygon(corners)
    return {
        "opening corners to the edge (mm)": round(diamond.exterior.distance(opening) * 10, 1),
        "screw holes to the edge (mm)": round(min(diamond.exterior.distance(Point(h).buffer(HOLE_R)) for h in holes) * 10, 1),
        "screw holes to the opening (mm)": round(min(opening.distance(Point(h).buffer(HOLE_R)) for h in holes) * 10, 1),
    }


def picture(before_dxf, after_dxf, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(13, 7.4), dpi=150)
    for ax, (dxf, title) in zip(axes, ((before_dxf, "before: MG90 opening"), (after_dxf, "after: MG996R opening"))):
        msp = ezdxf.readfile(dxf).modelspace()
        _, d_poly, inner = find_plate_2(msp)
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
    # the servos drawn on the plates: body (blue), mounting ears (red), output shaft (green)
    def servo(ax, centre, angle, body, ears, shaft_u, label):
        for (w, h), colour, lab in ((body, "#2563eb", label),) + (((ears, "#dc2626", "mounting ears"),) if ears else ()):
            rect = affinity.rotate(box(centre[0] - w / 2, centre[1] - h / 2, centre[0] + w / 2, centre[1] + h / 2), angle, origin=centre)
            rx, ry = rect.exterior.xy
            ax.plot([v * 10 for v in rx], [v * 10 for v in ry], color=colour, lw=1.0, ls="--", label=lab)
        sx = centre[0] + shaft_u * math.cos(math.radians(angle))
        sy = centre[1] + shaft_u * math.sin(math.radians(angle))
        ax.add_patch(plt.Circle((sx * 10, sy * 10), 3.0, color="#16a34a", alpha=0.85, label="output shaft"))
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=3, fontsize=9, frameon=False)
    # before: the MG90 sits in its own opening (23.0 x 12.2 mm, body 22.8 x 12.2), shaft at the plate centre
    _, _, inner_before = find_plate_2(ezdxf.readfile(before_dxf).modelspace())
    opening = max(inner_before, key=lambda t: t[1].area)[1]
    rect = list(opening.minimum_rotated_rectangle.exterior.coords)
    side = [(math.dist(rect[i], rect[i + 1]), math.degrees(math.atan2(rect[i + 1][1] - rect[i][1], rect[i + 1][0] - rect[i][0]))) for i in range(2)]
    long_angle = max(side)[1]
    c = opening.centroid
    # MG90: body 22.8 x 12.2, shaft 5.9 mm from the body centre toward the plate centre (its two old screw holes are not drawn as ears)
    toward = math.atan2(CENTRE[1] - c.y, CENTRE[0] - c.x)
    sign = 1 if math.cos(toward - math.radians(long_angle)) > 0 else -1
    servo(axes[0], (c.x, c.y), long_angle, (2.28, 1.22), None, sign * 0.59, "MG90 body 22.8 x 12.2")
    # after: the MG996R, shaft about 10 mm from one end of the body (either end: the opening is symmetrical)
    servo(axes[1], CENTRE, AXIS, BODY, (EARS, 0.3), 1.03, "MG996R body 40.7 x 19.7")
    for ax in axes:
        ax.set_xlim(CENTRE[0] * 10 - 48, CENTRE[0] * 10 + 48)
        ax.set_ylim(CENTRE[1] * 10 - 43, CENTRE[1] * 10 + 43)
    m = margins(find_plate_2(ezdxf.readfile(after_dxf).modelspace())[1])
    fig.text(0.5, 0.02, "   |   ".join(f"{k}: {v}" for k, v in m.items()), ha="center", fontsize=10)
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
                poly = Point(e.dxf.center.x, e.dxf.center.y).buffer(e.dxf.radius, 32) if e.dxftype() == "CIRCLE" else outline(e)
                if not poly.is_empty and base_poly.contains(poly):
                    keep.add(id(e))
        for e in list(msp):
            if id(e) not in keep:
                msp.delete_entity(e)
        alone.saveas(PLATE_ONLY)
        picture(before, PLATE_ONLY, PICTURE)
    print("plate 2 redrawn:", margins(d_poly))


if __name__ == "__main__":
    main()
