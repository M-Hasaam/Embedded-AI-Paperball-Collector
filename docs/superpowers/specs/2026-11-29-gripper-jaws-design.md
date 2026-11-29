# Longer angular jaws: design

Status: built on 2026-11-29, after the owner chose the angular look from three mock-ups.

## Why

The old jaw tips end 37 mm from the pivots, short of the middle of a 70 mm paper ball, so closing pushes the ball away.

## Owner's conditions

- The ball is grabbed below its middle: the jaws are 2 cm above the floor.
- Paper balls are irregular, not round.
- The servo must not be overloaded: a first, rounder and longer proposal was turned down as too long.

## Approaches

| Approach | Good | Trade-off | |
|---|---|---|---|
| Round curved claw (73, 66, 60 mm) | simple | disliked; 60 mm only holds by squeezing | |
| **A. Angular with grip bumps** | looks like the old jaws | | **Chosen** |
| B. Tapered claw, C. open frame | | not preferred; C breaks more easily | |

The chosen A was built with its tips reaching a little further across (closed gap 16 mm instead of 26 mm): in the lumpy ball
test this trapped 73 % of balls at the first touch instead of 63 %, with the same look.

## Design

- New finger on the old gear end and screw holes of parts 27 and 28; tips about 69 mm from the pivots; finger at least 4 mm
  wide; bumps on the inner face; blunted corners; 3 mm flat parts.
- Used with the 2.5:1 gears; open at 60. A grab at servo 140 was first planned; it was later found to let balls smaller
  than the opening drop through (see the README's closing angles).
- Two sizes (owner's request): tips 69 mm (recommended) and 57 mm from the pivots. The 57 mm pair traps a ball only by
  squeezing it.
- Files in `docs/gripper-jaws/`: generator, tests, DXF and STL of both sizes, one animated Blender model per size and a
  comparison picture.

## Added: balls from 4 to 8 cm (owner's request)

It has saw teeth on its inner face for grip (owner's request), cut into the face so the room for the ball is unchanged.
The 57 and 69 mm pairs drop small balls through. A third pair, `4to8cm`, was found by searching shapes: tips 60 mm out,
shallow, 7 mm apart when closed. It must close until it touches the ball and about 3 degrees of jaw further, so the closing
angle depends on the ball's size (table in the README). Aim for lumpy balls was at most 4 of 45 slipping out; the shape
does 6, all 6.8 cm or larger.

Not part of this work: the dashboard and car code, and the moves.
