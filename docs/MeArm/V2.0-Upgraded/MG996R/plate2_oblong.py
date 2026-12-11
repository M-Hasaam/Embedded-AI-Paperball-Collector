"""Plate 2 for the MG996R base servo, as an oblong.

The MG996R shaft is 9.6 mm from the middle of the servo body, along its length. The servo is mounted upright (long side along the long
side of the base plate, shaft end up), so the offset is only front-back and the shaft is on the centre line of the base plate. The whole
group (plate 2, its hole and the post holes) is moved SHIFT_UP = 7 mm toward the top of the sheet, as far from the bottom as the
base plate allows (8.4 mm of material left above the upper post holes), so the shaft is 7 mm above the old arm axis PIVOT.

Plate 2 is cut LYING DOWN (80 x 44 mm, long side across the base plate) and nested in the base plate, as the old diamond was. It is then
turned 90 degrees when it is mounted, so it stands on solid base plate material and the four post holes of the base plate (drawn at the
standing positions) have material around them. The hole it leaves in the base plate is the servo hole: 80 x 44 mm covers the servo body.

    python plate2_oblong.py        # redraws ../MeArmV2.0.dxf and MeArm-MG996R-plates-1-and-2.dxf from the old diamond version
"""
import math
from pathlib import Path
import ezdxf
from shapely.geometry import Point, box
import plate2_mg996r as old

HERE = Path(__file__).resolve().parent
FILES = (HERE.parent / "MeArmV2.0.dxf", HERE / "MeArm-MG996R-plates-1-and-2.dxf")
PIVOT = old.PIVOT                               # cm: the arm axis (where the MG90 shaft was)
SHAFT_OFFSET = 0.96                             # cm: shaft to the middle of the body (datasheet 9 to 10 mm, measure yours)
SHIFT_UP = 0.70                                 # cm: the whole plate 2 group is moved up (toward the top of the sheet), away from the bottom of the base plate
PLATE = (8.0, 4.4)                              # cm: plate 2 as cut (lying down)
OPENING = (4.14, 2.04)                          # cm: 41.4 x 20.4 mm, as plates 12 and 4
SCREWS = (4.95, 1.0)                            # cm: servo screw holes 49.5 x 10 mm apart
POSTS = (6.8, 2.0)                              # cm: the four post holes 68 x 20 mm apart (20 mm across keeps them clear of the old base plate hole at the lower left)
HOLE_R, POST_R, BASE_R = 0.1325, 0.1321, 0.1482
BODY = (4.07, 1.97)


def middle():
    """Middle of the servo body / of plate 2 when it is mounted."""
    return (PIVOT[0], PIVOT[1] - SHAFT_OFFSET + SHIFT_UP)


def shaft():
    """Where the servo shaft (the new arm axis) stands: SHIFT_UP above the old arm axis."""
    return (PIVOT[0], PIVOT[1] + SHIFT_UP)


def features(m=None):
    """Everything in the sheet view (plate 2 lying down) and the four base plate post holes (standing)."""
    x, y = m or middle()
    sign = (-1, 1)
    return {"plate": (x - PLATE[0] / 2, y - PLATE[1] / 2, x + PLATE[0] / 2, y + PLATE[1] / 2),
            "opening": (x - OPENING[0] / 2, y - OPENING[1] / 2, x + OPENING[0] / 2, y + OPENING[1] / 2),
            "screws": [(x + a * SCREWS[0] / 2, y + b * SCREWS[1] / 2) for a in sign for b in sign],
            "posts": [(x + a * POSTS[0] / 2, y + b * POSTS[1] / 2) for a in sign for b in sign],
            "base_posts": [(x + b * POSTS[1] / 2, y + a * POSTS[0] / 2) for a in sign for b in sign]}


def rect(msp, b, attribs):
    msp.add_lwpolyline([(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])], close=True, dxfattribs=attribs)


def redraw(path):
    doc = ezdxf.readfile(path)
    msp = doc.modelspace()
    d_entity, d_poly, inner = old.find_plate_2(msp)           # the old diamond version
    layer = d_entity.dxf.layer
    gone = [d_entity] + [e for e, _ in inner]
    for e in msp:                                              # its four base plate post holes
        if e.dxftype() == "CIRCLE" and abs(e.dxf.radius - old.BASE_R) < 1e-3 and 3.4 < math.dist((e.dxf.center.x, e.dxf.center.y), PIVOT) < 3.6:
            gone.append(e)
    for e in gone:
        msp.delete_entity(e)
    f = features()
    attribs = {"layer": layer, "lineweight": 9, "color": 256}
    rect(msp, f["plate"], attribs)
    rect(msp, f["opening"], attribs)
    for q in f["screws"]:
        msp.add_circle(q, HOLE_R, dxfattribs=attribs)
    for q in f["posts"]:
        msp.add_circle(q, POST_R, dxfattribs=attribs)
    for q in f["base_posts"]:
        msp.add_circle(q, BASE_R, dxfattribs=attribs)
    doc.saveas(path)
    return len(gone)


def checks(path):
    """Clearances in mm: everything else in the base plate against the new hole and the new post holes."""
    msp = ezdxf.readfile(path).modelspace()
    f = features()
    hole = box(*f["plate"])
    base = max((old.shape_of(e) for e in msp if e.dxftype() == "SPLINE"), key=lambda p: p.area)
    out = {"hole to base plate edge": hole.distance(base.exterior) * 10}
    others = [old.shape_of(e) for e in msp if e.dxftype() in ("CIRCLE", "SPLINE") and e.dxf.layer == "CUT"
              and old.shape_of(e).area < 0.2 and base.contains(old.shape_of(e)) and not hole.buffer(0.05).intersects(old.shape_of(e))]
    posts = [Point(q).buffer(BASE_R) for q in f["base_posts"]]
    out["base post holes to the hole"] = min(p.distance(hole) for p in posts) * 10
    out["base post holes to other holes"] = min(p.distance(o) for p in posts for o in others if o.distance(Point(PIVOT)) > 0.01 and not any(o.distance(p2) < 1e-6 for p2 in posts)) * 10
    out["base post holes to the base plate edge"] = min(p.distance(base.exterior) for p in posts) * 10
    return {k: round(v, 1) for k, v in out.items()}


def picture(out=HERE / "MeArm-MG996R-plate-2.png"):
    """Three views: the cut (plate 2 lying down in the base plate), the plate turned upright with the servo, and part 14 on the shaft."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from shapely import affinity
    msp = ezdxf.readfile(FILES[0]).modelspace()
    shapes = [(e, old.shape_of(e)) for e in msp if e.dxftype() in ("SPLINE", "CIRCLE", "LWPOLYLINE") and e.dxf.layer != "SHEET_FRAME"]
    base = max((p for _, p in shapes), key=lambda p: p.area)
    part14 = max((p for _, p in shapes if 20 < p.area < 30 and p.distance(Point(-17.78, -9.64)) < 0.3), key=lambda p: p.area)
    inner14 = [p for _, p in shapes if p is not part14 and part14.contains(p) and p.area < 3]
    f, m = features(), middle()
    c14 = part14.centroid
    mv = (shaft()[0] - c14.x, shaft()[1] - c14.y)
    def draw(ax, geom, **k):
        for g in ([geom] if geom.geom_type == "Polygon" else list(geom.geoms)):
            ax.plot(*g.exterior.xy, **k)
    fig, axs = plt.subplots(1, 3, figsize=(21, 8.2), dpi=100)
    for ax in axs:
        ax.set_xlim(-4.6, 5.9); ax.set_ylim(-16.1, -0.9); ax.set_aspect("equal"); ax.axis("off")
    ax = axs[0]
    draw(ax, base, color="#111", lw=1.2)
    ax.add_patch(plt.Rectangle(f["plate"][:2], PLATE[0], PLATE[1], fill=False, ec="#2563eb", lw=1.6))
    ax.add_patch(plt.Rectangle(f["opening"][:2], OPENING[0], OPENING[1], fill=False, ec="#2563eb"))
    for q in f["screws"]: ax.add_patch(plt.Circle(q, HOLE_R, fill=False, ec="#2563eb"))
    for q in f["posts"]: ax.add_patch(plt.Circle(q, POST_R, fill=False, ec="#2563eb"))
    for q in f["base_posts"]: ax.add_patch(plt.Circle(q, BASE_R, fill=False, ec="#111"))
    ax.set_title("1  The cut. Plate 2 (blue) is cut lying down, 80 x 44 mm, inside the\nbase plate; the four small black holes are for its posts when it is\nstanding. Base plate keeps material round them.", fontsize=10, loc="left")
    ax = axs[1]
    draw(ax, base, color="#111", lw=1.2)
    ax.add_patch(plt.Rectangle((m[0] - PLATE[1] / 2, m[1] - PLATE[0] / 2), PLATE[1], PLATE[0], fc="#dbeafe", ec="#2563eb", lw=1.6))
    ax.add_patch(plt.Rectangle((m[0] - 0.5, m[1] - 2.68), 1.0, 5.36, fc="#fee2e2", ec="#dc2626"))
    ax.add_patch(plt.Rectangle((m[0] - BODY[1] / 2, m[1] - BODY[0] / 2), BODY[1], BODY[0], fc="#fecaca", ec="#dc2626", lw=1.4))
    ax.add_patch(plt.Circle(shaft(), 0.55, fc="white", ec="#dc2626", lw=1.4)); ax.plot(*shaft(), "k+", ms=14, mew=2)
    for q in f["base_posts"]: ax.add_patch(plt.Circle(q, BASE_R, fc="white", ec="#111"))
    ax.set_title("2  Plate 2 turned upright and fixed on the four posts, servo fitted\n(red). The shaft (circle) is the new arm axis (+), 7 mm above the\nold one; the servo body is 9.6 mm below it.", fontsize=10, loc="left")
    ax = axs[2]
    draw(ax, base, color="#9ca3af", lw=1)
    ax.add_patch(plt.Rectangle((m[0] - PLATE[1] / 2, m[1] - PLATE[0] / 2), PLATE[1], PLATE[0], fill=False, ec="#93c5fd", lw=1.4))
    p14 = affinity.translate(part14, *mv)
    draw(ax, p14, color="#111", lw=1.6)
    for q in inner14: draw(ax, affinity.translate(q, *mv), color="#111", lw=1.2)
    ax.plot(*shaft(), "k+", ms=14, mew=2)
    below = (p14.bounds[1] - (m[1] - PLATE[0] / 2)) * 10
    ax.set_title(f"3  Part 14 on the shaft, centred on the new arm axis. Plate 2 sticks\nout {below:.0f} mm below it and is {PLATE[1] * 10:.0f} mm wide against part 14's {(p14.bounds[2] - p14.bounds[0]) * 10:.0f} mm.", fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(out, facecolor="white")


if __name__ == "__main__":
    for p in FILES:
        n = redraw(p)
        print(p.name, "- took out", n, "old shapes;", checks(p))
    picture()
