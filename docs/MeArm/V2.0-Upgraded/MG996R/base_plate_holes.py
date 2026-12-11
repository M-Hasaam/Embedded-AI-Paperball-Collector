"""Base plate (part 1): takes out the eight unused original holes and adds four 3 mm holes in the corners for feet or standoffs.

The eight holes (all 3.0 mm) were holes for the original kit's controller board and wiring; nothing on the arm uses them.
The positions below are measured from the top left corner of the plate, in mm.   python base_plate_holes.py
"""
from pathlib import Path
import ezdxf
import plate2_mg996r as old

HERE = Path(__file__).resolve().parent
FILES = (HERE.parent / "MeArmV2.0.dxf", HERE / "MeArm-MG996R-plates-1-and-2.dxf")
UNUSED = ((27, 134), (29, 85), (79, 101), (79, 129), (8, 86), (86, 86), (12, 121), (78, 121))   # (from the left, from the top) mm
FEET_INSET = 8.0                                # mm from both edges of the plate
FEET_R = 0.15                                   # cm: 3.0 mm holes (M3)


def run(path):
    doc = ezdxf.readfile(path)
    msp = doc.modelspace()
    base = max((old.shape_of(e) for e in msp if e.dxftype() == "SPLINE"), key=lambda p: p.area)
    x0, y0, x1, y1 = base.bounds
    gone = 0
    for e in list(msp):
        if e.dxftype() in ("CIRCLE", "SPLINE") and e.dxf.layer == "CUT":
            p = old.shape_of(e)
            if p.area < 0.3 and base.contains(p):
                if any(abs(p.centroid.x - (x0 + a / 10)) < 0.05 and abs(p.centroid.y - (y1 - b / 10)) < 0.05 for a, b in UNUSED):
                    msp.delete_entity(e); gone += 1
    k = FEET_INSET / 10
    feet = [(x0 + k, y0 + k), (x1 - k, y0 + k), (x0 + k, y1 - k), (x1 - k, y1 - k)]
    for q in feet:
        if any(e.dxftype() == "CIRCLE" and abs(e.dxf.center.x - q[0]) < 0.01 and abs(e.dxf.center.y - q[1]) < 0.01 for e in msp):
            continue                            # already there (the script can run twice)
        msp.add_circle(q, FEET_R, dxfattribs={"layer": "CUT", "lineweight": 9, "color": 256})
    doc.saveas(path)
    return gone, round(min(base.exterior.distance(old.Point(q).buffer(FEET_R)) for q in feet) * 10, 1)


if __name__ == "__main__":
    for p in FILES:
        print(p.name, "holes removed, feet holes to the plate edge (mm):", run(p))
