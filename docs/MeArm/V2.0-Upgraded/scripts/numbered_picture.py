"""Draws MeArmV2.0-numbered.png: the cut sheet MeArmV2.0.dxf plus the part numbers in MeArmV2.0-labels.dxf.

blue = plates changed for the MG996R servos (2, 4, 8, 12 and washers), red = new gripper parts, black = unchanged originals.
"""
from pathlib import Path
import ezdxf
from ezdxf import bbox, path as ezpath
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
FRAME = (-23.96322, -20.71493, 6.03678, -0.71493)    # the sheet outline: 300 x 200 mm, it is also in the DXF (layer SHEET_FRAME)
RIGHT = FRAME[2]
BLUE, RED, BLACK, GREY = "#2563eb", "#dc2626", "#111111", "#6b7280"
PLATES = ((-2.2, -20.59, 4.15, -15.86), (-8.69, -20.6, -2.34, -15.13), (-15.37, -12.13, -9.95, -8.47), (-11.33, -9.46, -11.03, -9.16))
PLATE_2 = (-3.45, -7.90, 4.70, -3.45)          # plate 2 (lying down), its opening and holes; the four standing post holes of the base plate are outside this box
POST_HOLES = tuple((x - 0.16, y - 0.16, x + 0.16, y + 0.16) for x in (-0.391, 1.609) for y in (-9.078, -2.278))   # the four standing post holes in the base plate
WASHER_R = 0.35


def inside(b, box, tol=0.03):
    return (b.extmin.x >= box[0] - tol and b.extmin.y >= box[1] - tol and b.extmax.x <= box[2] + tol and b.extmax.y <= box[3] + tol)


def colour_of(e):
    b = bbox.extents([e])
    if e.dxf.layer == "LONG_JAWS":
        return RED
    if e.dxf.layer == "CUT":
        if any(inside(b, p) for p in PLATES) or inside(b, PLATE_2) or any(inside(b, q) for q in POST_HOLES):
            return BLUE
        if e.dxftype() == "LWPOLYLINE":
            return RED
        if e.dxftype() == "CIRCLE" and (abs(e.dxf.radius - WASHER_R) < 1e-6 or e.dxf.radius in (0.16, 0.133)):
            return BLUE
    return BLACK


def main(out=HERE.parent / "MeArmV2.0-numbered.png", dpi=200):
    fig = plt.figure(figsize=(16, 16 * (FRAME[3] - FRAME[1] + 1.5 + 2.0) / (RIGHT - FRAME[0] + 1.4)), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    for name, lw, fixed in (("sheet", 0.6, None), ("labels", 0.8, GREY)):
        doc = ezdxf.readfile(HERE.parent / "MeArmV2.0.dxf" if name == "sheet" else HERE / "MeArmV2.0-labels.dxf")
        for e in doc.modelspace():
            if e.dxf.layer == "SHEET_FRAME":
                continue                        # drawn below in light grey
            pts = [(v.x, v.y) for v in ezpath.make_path(e).flattening(0.01)]
            c = fixed or colour_of(e)
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color=c, lw=lw * (1.5 if c == RED and fixed is None else 1))
    ax.plot([FRAME[0], FRAME[2], FRAME[2], FRAME[0], FRAME[0]], [FRAME[1], FRAME[1], FRAME[3], FRAME[3], FRAME[1]], color="#a1a1aa", lw=0.5)
    for i, (t, c) in enumerate((("blue: plates changed for the MG996R servos (2, 4, 8, 12)", BLUE),
                                ("red: new gripper parts (new gears + long 4-8 cm jaws)", RED),
                                ("black: unchanged original parts (plates, small jaws)", BLACK),
                                ("cut from 3 mm acrylic, sheet 300 x 200 mm", "#374151"))):
        ax.text(FRAME[0] + 0.3, FRAME[1] - 0.25 - 0.45 * i, t, color=c, fontsize=11, va="top", weight="bold")
    ax.set_xlim(FRAME[0] - 0.7, RIGHT + 0.7)
    ax.set_ylim(FRAME[1] - 2.7, FRAME[3] + 0.8)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.savefig(out, facecolor="white")


if __name__ == "__main__":
    main()
