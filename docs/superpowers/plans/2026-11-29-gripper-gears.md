# Gripper 2.5:1 Gears Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A 10-tooth servo gear and a 25-tooth jaw gear that replace the gripper's two driving gears, as DXF and STL files.

**Architecture:** `docs/gripper-gears/gears.py` computes the involute outlines in Python, writes OpenSCAD source for each part
and renders DXF, STL and a preview with OpenSCAD. Tests check the numbers, the rendered parts, and the pair's motion over the
whole servo range.

**Tech Stack:** Python 3.12 (`C:\Users\HP\AppData\Local\Programs\Python\Python312\python.exe`), stdlib only, `unittest`;
OpenSCAD 2021.01 (`C:\Program Files\OpenSCAD\openscad.com`, or `$env:OPENSCAD`).

**Spec:** `docs/superpowers/specs/2026-11-29-gripper-gears-design.md`

## Global Constraints

- Add no packages. Do not change the dashboard, the car code or `docs/gripper-reduction/`.
- **Coordinates:** mm and degrees, seen from the gear side. Servo shaft at (0, 0); jaw pivot at `PIVOT = (25.9, 9.05)`;
  angles counter-clockwise from +x, which is the direction from a jaw pivot to its second screw with the jaw closed.
- `TEETH_PINION = 10`, `TEETH_GEAR = 25`, `MODULE = 2 * hypot(*PIVOT) / 35`, `PRESSURE = 20`, `SHIFT = 0.4` (pinion +, gear -),
  tip radius: pinion `r + 1.25 * MODULE` (shortened, so its teeth keep about 0.7 mm on top), gear `r + (1 - SHIFT) * MODULE`;
  root radius `r - (1.25 ∓ SHIFT) * MODULE`; `BACKLASH = 0.2` (half off each gear's tooth thickness), `THICKNESS = 3.0`.
  So `radii(10, 0.4)` and `radii(25, -0.4)` give these (the pinion is the one with the positive shift).
- **Pinion local frame:** the horn arm points along +x. Horn boss hole radius 3.62. Lower layer: a tab of half width 3.1
  ending round at 18.47, with a slot x 9.19 to 16.33, half width 1.02. Upper layer: a pocket that is the hull of a circle
  radius 3.85 at the centre and a circle radius 2.4 at (19, 0).
- **Jaw gear:** pivot hole radius 1.325, second hole radius 1.495 at (9, 0) from the pivot; teeth over the arc 77 to 235
  degrees about the pivot (jaw closed; spare teeth: two at the open side, one at the closed side); inner corners of both
  gears rounded with radius 0.3 (owner's requests); elsewhere a hub of radius 6.5 and an arm (half width 5 at the pivot,
  4 at the second hole); three holes of radius 3 at 10.8 from the pivot, at 112, 156 and 200 degrees (owner's request).
- **Motion:** servo `s` from 0 (open) to 180 (closed). Horn direction = `90 + s`. Jaw opening = `(180 - s) * 10 / 25`,
  counter-clockwise about the pivot. At `s = 180` a jaw gear tooth is centred on the line to the servo shaft and the pinion
  has a gap there.
- Commit only when the owner asks, only the files each task names, and with no attribution lines in the message.

## Review Focus

1. A real horn longer or wider than the model: the pocket and slot are constants, and the README says to check them. (Task 3)
2. The gear mounted a tooth or a spline step off, so the jaws do not reach closed at 180: the README gives the mounting pose
   (slider 90, horn straight away from the jaw gear, jaws about 36 degrees from closed). (Task 3)
3. Driving the old range limit or the old gears with the new software angles: the README says the software changes come only
   after fitting, and what they are. (Task 3)
4. A laser's cut width making the teeth loose or a printer's making them tight: `--backlash` changes it. (Task 2)
5. The screw at the other jaw's pivot standing up into the gear layer: a hand check in the README. (Task 3)

---

### Task 1: Gear geometry

**Files:** Create `docs/gripper-gears/gears.py`, `docs/gripper-gears/test_gears.py`

**Interfaces:**
- Produces: the constants; `outline(teeth: int, shift: float, backlash: float = BACKLASH) -> list[tuple[float, float]]`
  (a whole gear centred on (0, 0), one tooth centred on +x, counter-clockwise); `radii(teeth, shift) -> tuple[pitch, tip, root]`;
  `jaw_opening(servo: float) -> float`; `horn_direction(servo: float) -> float`.

- [ ] **Step 1: Write the failing tests**

```python
class GeometryTest(unittest.TestCase):
    def test_the_centres_stay_where_they_are(self):
        pinion, jaw = gears.radii(10, 0.4), gears.radii(25, -0.4)
        self.assertAlmostEqual(pinion[0] + jaw[0], math.hypot(25.9, 9.05), delta=1e-6)
        self.assertAlmostEqual(gears.MODULE, 1.568, delta=0.001)

    def test_each_tooth_tip_clears_the_other_root(self):
        c = math.hypot(25.9, 9.05)
        pinion, jaw = gears.radii(10, 0.4), gears.radii(25, -0.4)
        self.assertGreater(c - pinion[1] - jaw[2], 0.3)
        self.assertGreater(c - jaw[1] - pinion[2], 0.3)

    def test_the_outlines_have_the_teeth_and_stay_between_root_and_tip(self):
        for teeth, shift in ((10, 0.4), (25, -0.4)):
            pitch, tip, root = gears.radii(teeth, shift)
            r = [math.hypot(x, y) for x, y in gears.outline(teeth, shift)]
            self.assertAlmostEqual(max(r), tip, delta=0.01)
            self.assertGreaterEqual(min(r), root - 0.01)
            out = [value > pitch for value in r]
            self.assertEqual(sum(a and not b for a, b in zip(out, out[1:] + out[:1])), teeth)

    def test_the_teeth_are_not_pointed(self):
        tip = gears.radii(10, 0.4)[1]
        top = [(x, y) for x, y in gears.outline(10, 0.4) if math.hypot(x, y) > tip - 0.005 and abs(math.atan2(y, x)) < 0.3]
        self.assertGreater(max(y for _, y in top) - min(y for _, y in top), 0.4)

    def test_the_servo_range_moves_the_jaws_as_far_as_today(self):
        self.assertEqual((gears.jaw_opening(180), gears.jaw_opening(0)), (0.0, 72.0))
        self.assertEqual((gears.horn_direction(180), gears.horn_direction(0)), (270.0, 90.0))
```

- [ ] **Step 2: Run** (in `docs/gripper-gears`) `& "C:\Users\HP\AppData\Local\Programs\Python\Python312\python.exe" -B -m unittest test_gears -v`; expected: `No module named 'gears'`
- [ ] **Step 3: Implement.** Involute flank from the base circle (or the root, whichever is larger) to the tip; tooth thickness
  at the pitch circle `MODULE * (pi / 2 + 2 * shift * tan(PRESSURE)) - backlash / 2`; below the base circle the flank runs straight
  inward to the root.
- [ ] **Step 4: Run again**; expected: 5 tests, OK
- [ ] **Step 5: Commit** both files: `feat(arm): involute outlines for the gripper's 2.5:1 gears`

---

### Task 2: Parts, motion checks and files

**Files:** Modify both; create `docs/gripper-gears/files/` (`pinion_lower.dxf`, `pinion_upper.dxf`, `jaw_gear.dxf`,
`pinion.stl`, `jaw_gear.stl`)

**Interfaces:**
- Consumes: Task 1.
- Produces: `part_scad(name: str, backlash=BACKLASH) -> str` (2D OpenSCAD for `"pinion_lower"`, `"pinion_upper"`,
  `"jaw_gear"`, in its own frame: pinion at the servo shaft with the horn along +x, jaw gear at its pivot with the jaw closed);
  `horn_scad() -> str` (the horn arm's footprint, the pocket less 0.3); `posed_scad(name: str, servo: float, extra: float = 0) -> str`
  (the part in gripper coordinates at that servo angle; `extra` turns a pinion part further without moving the jaw gear;
  `name` may also be `"horn"`); `render(source, out, options=()) -> Path` (raises `RuntimeError` with OpenSCAD's text);
  `build(out_dir, backlash=BACKLASH) -> list[Path]`; command line `python gears.py [--backlash 0.3]` builds into `files/`.

`pinion.stl` is the lower layer (z 0 to 3) and the upper (z 3 to 6) as one body; `jaw_gear.stl` is 3 mm thick.

- [ ] **Step 1: Write the failing tests.** `is_empty(source)`: render to DXF or STL and report OpenSCAD's
  `top level object is empty`. `overlaps(pairs)`: one render of the union of `intersection()` for all the given pairs, so a
  whole sweep costs one render. `SERVO = range(0, 181, 3)`.

```python
class MotionTest(unittest.TestCase):
    def test_the_gears_never_overlap(self):
        self.assertFalse(overlaps([(gears.posed_scad(p, s), gears.posed_scad("jaw_gear", s))
                                   for s in SERVO for p in ("pinion_lower", "pinion_upper")]))

    def test_the_teeth_stay_close_enough_to_drive(self):
        for s in range(0, 181, 12):
            for nudge in (-4, 4):                       # a pinion turned this far alone must hit a tooth
                self.assertTrue(overlaps([(gears.posed_scad("pinion_lower", s, nudge),
                                           gears.posed_scad("jaw_gear", s))]), (s, nudge))

    def test_the_horn_and_its_tab_never_touch_the_jaw_gear(self):
        self.assertFalse(overlaps([(gears.posed_scad("horn", s), gears.posed_scad("jaw_gear", s)) for s in SERVO]))

    def test_the_overlap_check_can_see_a_collision(self):
        self.assertTrue(overlaps([(gears.posed_scad("horn", 0), gears.posed_scad("horn", 0))]))

class FileTest(unittest.TestCase):
    def test_all_files_are_made_and_each_stl_is_one_closed_piece(self):
        # BUILT = build(temporary folder): the five names above, none empty; for the two STL: every edge in exactly two
        # triangles, one connected piece, z (0, 6) for pinion.stl and (0, 3) for jaw_gear.stl
    def test_the_holes_are_where_the_old_parts_have_them(self):
        # jaw_gear is empty inside circles radius 1.25 at (0, 0) and 1.47 at (9, 0), and solid in a ring just outside both;
        # pinion_lower is empty inside radius 3.55 at (0, 0) and along the slot
    def test_the_backlash_can_be_changed(self):
        self.assertNotEqual(gears.part_scad("jaw_gear", 0.4), gears.part_scad("jaw_gear"))
```

Write the two commented tests in full, with `is_empty` of intersections and differences.

- [ ] **Step 2: Run**; expected: failures naming the missing functions
- [ ] **Step 3: Implement.** Rotate each outline so the closed pose meshes as the constraints say. A part is a 2D shape
  (`union`/`difference` of the outline, circles and hulls); the jaw gear is the outline cut to the teeth arc, joined with the
  body circle, less the holes.
- [ ] **Step 4: Run**; expected: 12 tests, OK. If the gears overlap or the horn touches, fix the shape within the spec; if
  that is impossible, stop and report.
- [ ] **Step 5: Build:** `python -B gears.py`; expected: five paths under `files/`
- [ ] **Step 6: Commit** `gears.py`, `test_gears.py`, `files/`: `feat(arm): 2.5:1 gripper gears for laser cutting or printing`

---

### Task 3: Preview and instructions

**Files:** Create `docs/gripper-gears/preview.png`, `docs/gripper-gears/README.md`; modify both Python files

**Interfaces:** Produces `preview(out: Path) -> Path` and command line `--preview`.

- [ ] **Step 1: Write the failing test** `test_the_preview_picture_is_made` (PNG signature, more than 5000 bytes); run it.
- [ ] **Step 2: Implement:** seen from above, servo 180, 90 and 0 side by side: pinion, horn and jaw gear in different colours.
- [ ] **Step 3: Render and look at it.** Expected: meshing teeth in all three, the horn always away from the jaw gear.
- [ ] **Step 4: Write `README.md`** for the owner: files; laser cutting (3 mm, glue the two pinion layers aligned on the horn
  hole and a screw through the slot) or printing; check first on the real gripper: 27.4 mm between centres, horn fits the
  pocket and slot, the other pivot's screw end stays below the jaw gear; fit with the old software (slider 90, horn pointing
  straight away from the jaw gear, jaws about 36 degrees from closed); only then the software changes (gripper limit 120 to
  180 in `AI_Car.ino` and `dashboard.py`, closing angle about twice the old touching angle, plus 2 to 3 degrees, never into a
  stall); `--backlash`.
- [ ] **Step 5: Run all tests**; expected: 13 tests, OK
- [ ] **Step 6: Commit** the four files: `docs(arm): how to make and fit the 2.5:1 gripper gears`
