"""The two gears that drive the gripper's jaws, 2.5:1, for laser cutting or 3D printing. See README.md.

Millimetres and degrees, seen from the gear side. The servo shaft is at (0, 0), the jaw pivot at PIVOT. Angles run
counter-clockwise from +x, the direction from a jaw pivot to its second screw with the jaw closed.
"""
import argparse
import math
import os
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
OPENSCAD = os.environ.get("OPENSCAD", r"C:\Program Files\OpenSCAD\openscad.com")

PIVOT = (25.9, 9.05)            # the jaw pivot, measured from the servo shaft (gripper_before.blend)
CENTRES = math.hypot(*PIVOT)
TEETH_PINION, TEETH_GEAR = 10, 25
MODULE = 2 * CENTRES / (TEETH_PINION + TEETH_GEAR)      # so that neither centre has to move
PRESSURE = 20.0
SHIFT = 0.4                     # profile shift: + on the small gear (no undercut), the same - on the big one
PINION_ADDENDUM = 1.25          # modules above the pitch circle; shortened from 1.4 so the teeth are not pointed
BACKLASH = 0.2                  # play between the teeth, half taken off each gear
THICKNESS = 3.0
FLANK_STEPS = 10
ROUND = 90                      # segments of a full circle

# the servo gear, in its own frame with the horn arm along +x (holes and slot as in part_30)
BOSS_HOLE = 3.62                # radius, over the horn's boss
TAB_HALF, TAB_END = 3.1, 18.47  # the tab of the lower layer that carries the slot
SLOT_FROM, SLOT_TO, SLOT_HALF = 9.19, 16.33, 1.02
POCKET_BOSS, POCKET_TIP, HORN_END = 3.85, 2.4, 19.0     # the upper layer's pocket: round the boss, round the arm's end
HORN_PLAY = 0.3                 # the horn is this much smaller than its pocket

# the jaw gear, in its own frame with the pivot at (0, 0) and the jaw closed. Hole radii as in the owner's MG996R parts
# (docs/MeArm/V2.0-Upgraded/MG996R/MeArm-MG996R-parts-12-and-4.dxf), where the screws fitted: 2.65 across to grip the screw at
# the pivot, 2.99 to let it pass at the second hole (where part_26 has them, 9 mm apart)
PIVOT_HOLE, SECOND_HOLE, SECOND_AT = 2.65 / 2, 2.99 / 2, 9.0
# the teeth that meet the servo gear, with spare ones for adjusting: two at the open side, one at the closed side
TEETH_ARC = (77.0, 235.0)
HUB_RADIUS = 6.5                # round the pivot, where there are no teeth
ARM_AT_PIVOT, ARM_END = 5.0, 4.0        # half widths of the arm to the second screw
LIGHT_RADIUS, LIGHT_AT, LIGHT_ANGLES = 3.0, 10.8, (112.0, 156.0, 200.0)     # three holes that save weight

ROOT_ROUND = 0.3                # radius put in the inner corners of both gears, so small teeth do not crack there

PARTS = ("pinion_lower", "pinion_upper", "jaw_gear")
PREVIEW_SERVO = (180, 90, 0)    # closed, half open, open
PREVIEW_APART = 75


def radii(teeth, shift):
    """(pitch, tip, root) radius of a gear; the small gear is the one with the positive shift."""
    pitch = MODULE * teeth / 2
    addendum = PINION_ADDENDUM if shift > 0 else 1 + shift
    return pitch, pitch + addendum * MODULE, pitch - (1.25 - shift) * MODULE


def _involute(angle):
    return math.tan(angle) - angle


def outline(teeth, shift, backlash=BACKLASH):
    """A whole gear centred on (0, 0), counter-clockwise, with one tooth centred on +x."""
    pitch, tip, root = radii(teeth, shift)
    pressure = math.radians(PRESSURE)
    base = pitch * math.cos(pressure)
    thickness = MODULE * (math.pi / 2 + 2 * shift * math.tan(pressure)) - backlash / 2
    start = max(base, root)

    def half_angle(radius):             # half the tooth's width at this radius, as an angle
        return thickness / (2 * pitch) + _involute(pressure) - _involute(math.acos(min(1.0, base / radius)))

    # one flank from the root outward: (radius, half angle); below the base circle it runs straight in to the root
    flank = [(root, half_angle(start))] if root < start else []
    flank += [(radius, half_angle(radius))
              for radius in (start + (tip - start) * i / FLANK_STEPS for i in range(FLANK_STEPS + 1))]
    step = 2 * math.pi / teeth
    points = []
    for tooth in range(teeth):
        middle = tooth * step
        top = flank[-1][1]
        polar = [(radius, middle - half) for radius, half in flank]
        polar += [(tip, middle - top + 2 * top * i / 4) for i in range(1, 4)]
        polar += [(radius, middle + half) for radius, half in reversed(flank)]
        bottom = flank[0][1]
        gap = step - 2 * bottom
        polar += [(root, middle + bottom + gap * i / 4) for i in range(1, 4)]
        points += [(radius * math.cos(angle), radius * math.sin(angle)) for radius, angle in polar]
    return points


def jaw_opening(servo):
    """How far each jaw is open (degrees from closed) at this servo angle: 0 = open, 180 = closed."""
    return (180 - servo) * TEETH_PINION / TEETH_GEAR


def horn_direction(servo):
    """Where the horn arm points at this servo angle."""
    return 90.0 + servo


# ---- OpenSCAD source -----------------------------------------------------------------------------------------------

def _circle(x, y, radius):
    return f"translate([{x:.4f}, {y:.4f}]) circle(r={radius:.4f}, $fn={ROUND});"


def _polygon(points):
    return "polygon([" + ", ".join(f"[{x:.4f}, {y:.4f}]" for x, y in points) + "]);"


def _hull(*shapes):
    return f"hull() {{ {' '.join(shapes)} }}"


def _horn(boss, tip):
    return _hull(_circle(0, 0, boss), _circle(HORN_END, 0, tip))


def _rounded(shape):
    """The shape with its inner corners rounded: grown, then shrunk by the same amount. Outer corners stay as they are."""
    return f"offset(r={-ROOT_ROUND}, $fn={ROUND}) offset(r={ROOT_ROUND}, $fn={ROUND}) {shape}"


def _closed_line():
    """The direction from the servo shaft to the jaw pivot."""
    return math.degrees(math.atan2(PIVOT[1], PIVOT[0]))


def _pinion_shapes(backlash):
    """The servo gear's 2D shapes: (teeth, tab, the lower layer's hole and slot, the upper layer's pocket)."""
    # a gap sits on the line to the jaw pivot when the jaws are closed (horn at horn_direction(180))
    turn = _closed_line() - horn_direction(180) - 180 / TEETH_PINION
    teeth = _rounded(f"rotate([0, 0, {turn:.4f}]) {_polygon(outline(TEETH_PINION, SHIFT, backlash))}")
    tab = _hull(_circle(TAB_END - TAB_HALF, 0, TAB_HALF),
                f"translate([0, {-TAB_HALF}]) square([{TAB_END - TAB_HALF:.4f}, {2 * TAB_HALF}]);")
    slot = _hull(_circle(SLOT_FROM + SLOT_HALF, 0, SLOT_HALF), _circle(SLOT_TO - SLOT_HALF, 0, SLOT_HALF))
    return teeth, tab, f"{_circle(0, 0, BOSS_HOLE)} {slot}", _pocket()


def _pocket():
    """What the upper layer loses: the room for the horn arm, and the whole of every tooth that room would break (their
    tips would be left as loose scraps)."""
    step = 360 / TEETH_PINION
    first = (_closed_line() - horn_direction(180) - step / 2) % step            # a tooth's middle, near the arm
    root = radii(TEETH_PINION, SHIFT)[2]
    half_width = POCKET_BOSS + (POCKET_TIP - POCKET_BOSS) * root / HORN_END     # of the pocket, where it crosses the root
    reach = math.degrees(math.asin(half_width / root))
    broken = [first + k * step for k in range(-2, 3) if abs(first + k * step) < reach + step / 4]
    # a wedge from the gap before the first broken tooth to the gap after the last one
    low, high = min(broken) - step / 2 - 6, max(broken) + step / 2 + 6     # on to just short of the next whole tooth
    wedge = [(0.0, 0.0)] + [(20 * math.cos(math.radians(a)), 20 * math.sin(math.radians(a)))
                            for a in (low + (high - low) * i / 8 for i in range(9))]
    return f"union() {{ {_horn(POCKET_BOSS, POCKET_TIP)} {_polygon(wedge)} }}"


def part_scad(name, backlash=BACKLASH, kerf=0.0):
    """One part as a 2D shape in its own frame: "pinion_lower", "pinion_upper" or "jaw_gear". With a kerf (the width a
    laser burns away) the outline is drawn half of it larger and the holes half of it smaller."""
    if kerf:
        return f"offset(delta={kerf / 2:.4f}) {part_scad(name, backlash)}"
    if name == "jaw_gear":
        # a tooth sits on the line to the servo shaft when the jaw is closed
        turn = _closed_line() + 180
        teeth = f"rotate([0, 0, {turn:.4f}]) {_polygon(outline(TEETH_GEAR, -SHIFT, backlash))}"
        low, high = TEETH_ARC
        reach = 2 * radii(TEETH_GEAR, -SHIFT)[1]
        arc = [(0.0, 0.0)] + [(reach * math.cos(math.radians(a)), reach * math.sin(math.radians(a)))
                              for a in (low + (high - low) * i / 12 for i in range(13))]
        arm = _hull(_circle(0, 0, ARM_AT_PIVOT), _circle(SECOND_AT, 0, ARM_END))
        solid = f"union() {{ intersection() {{ {teeth} {_polygon(arc)} }} {_circle(0, 0, HUB_RADIUS)} {arm} }}"
        light = [_circle(LIGHT_AT * math.cos(math.radians(a)), LIGHT_AT * math.sin(math.radians(a)), LIGHT_RADIUS)
                 for a in LIGHT_ANGLES]
        holes = f"{_circle(0, 0, PIVOT_HOLE)} {_circle(SECOND_AT, 0, SECOND_HOLE)} {' '.join(light)}"
        return f"difference() {{ {_rounded(solid)} {holes} }}"
    teeth, tab, cuts, pocket = _pinion_shapes(backlash)
    if name == "pinion_lower":
        return f"difference() {{ union() {{ {teeth} {tab} }} {cuts} }}"
    if name == "pinion_upper":
        return f"difference() {{ {teeth} {pocket} }}"
    raise ValueError(f"unknown part: {name}")


def horn_scad():
    """The horn arm's footprint, in the servo gear's frame."""
    return _horn(POCKET_BOSS - HORN_PLAY, POCKET_TIP - HORN_PLAY)


def posed_scad(name, servo, extra=0.0):
    """A part (or "horn") where it is at this servo angle, in gripper coordinates. `extra` turns a servo-gear part further
    without moving the jaw gear."""
    if name == "jaw_gear":
        return f"translate([{PIVOT[0]}, {PIVOT[1]}]) rotate([0, 0, {jaw_opening(servo):.4f}]) {part_scad(name)}"
    shape = horn_scad() if name == "horn" else part_scad(name)
    return f"rotate([0, 0, {horn_direction(servo) + extra:.4f}]) {shape}"


def preview_scad():
    """Seen from above at the servo angles of PREVIEW_SERVO, left to right: jaw gear blue, servo gear orange (the upper layer
    lighter, with its pocket), horn arm black."""
    scenes = []
    for number, servo in enumerate(PREVIEW_SERVO):
        things = [f'color("steelblue") linear_extrude(1) {posed_scad("jaw_gear", servo)}',
                  f'color("darkorange") translate([0, 0, 1]) linear_extrude(1) {posed_scad("pinion_lower", servo)}',
                  f'color("gold") translate([0, 0, 2]) linear_extrude(1) {posed_scad("pinion_upper", servo)}',
                  f'color([0.15, 0.15, 0.15]) translate([0, 0, 3]) linear_extrude(1) {posed_scad("horn", servo)}']
        scenes.append(f"translate([{number * PREVIEW_APART}, 0, 0]) {{ {' '.join(things)} }}")
    return " ".join(scenes)


# ---- files ---------------------------------------------------------------------------------------------------------

def render(source, out, options=()):
    """Make `out` (DXF, STL or PNG, by its name) from OpenSCAD source. Raises RuntimeError with OpenSCAD's own words."""
    out = Path(out)
    with tempfile.TemporaryDirectory() as folder:
        scad = Path(folder) / "part.scad"
        scad.write_text(source + "\n", encoding="ascii")
        done = subprocess.run([OPENSCAD, "-o", str(out), *options, str(scad)], capture_output=True, text=True)
    if done.returncode != 0 or not out.exists():
        raise RuntimeError(f"OpenSCAD could not make {out.name}: {done.stderr}{done.stdout}")
    return out


def build(out_dir, backlash=BACKLASH, kerf=0.0):
    """The DXF files for laser cutting (allowing for the kerf) and the STL files for printing, in out_dir."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    made = [render(part_scad(name, backlash, kerf), out_dir / f"{name}.dxf") for name in PARTS]
    layer = f"linear_extrude({THICKNESS})"
    # the printed servo gear: the teeth in one piece through both layers, so that no sliver is left between them
    teeth, tab, cuts, pocket = _pinion_shapes(backlash)
    pinion = (f"difference() {{ union() {{ linear_extrude({2 * THICKNESS}) {teeth} {layer} {tab} }} "
              f"translate([0, 0, -0.01]) linear_extrude({THICKNESS + 0.01}) union() {{ {cuts} }} "
              f"translate([0, 0, {THICKNESS}]) linear_extrude({THICKNESS + 0.01}) {pocket} }}")
    made.append(render(pinion, out_dir / "pinion.stl"))
    made.append(render(f"{layer} {part_scad('jaw_gear', backlash)}", out_dir / "jaw_gear.stl"))
    return made


def preview(out):
    """The picture of preview_scad(), straight from above."""
    middle = PREVIEW_APART * (len(PREVIEW_SERVO) - 1) / 2 + 15
    return render(preview_scad(), out,
                  ("--projection=o", f"--camera={middle},6,0,0,0,0,180", "--imgsize=1600,520"))


def main():
    parser = argparse.ArgumentParser(description="Build the files of the gripper's 2.5:1 gears.")
    parser.add_argument("--backlash", type=float, default=BACKLASH, help="play between the teeth in mm (default %(default)s)")
    parser.add_argument("--kerf", type=float, default=0.0,
                        help="width your laser burns away, in mm, allowed for in the DXF files (default %(default)s)")
    parser.add_argument("--preview", action="store_true", help="also draw preview.png")
    args = parser.parse_args()
    for path in build(HERE / "files", args.backlash, args.kerf):
        print(path)
    if args.preview:
        print(preview(HERE / "preview.png"))


if __name__ == "__main__":
    main()
