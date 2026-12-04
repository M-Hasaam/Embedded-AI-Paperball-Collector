# Search memory: what Collect has searched and where it saw balls

## Intent

Collect finds a ball, delivers it, and then searches the whole work area again, forgetting where it has already looked and the other
balls it saw on the way. Give it a memory: where it has searched (green on the map) and where it saw balls (blue), and use it, so
that after a delivery the car goes straight to a remembered ball, and otherwise only to what it has not yet searched.

Success: with several balls spread over the area, the car delivers them in clearly less time than without the memory, never searches
a place twice without a reason, ends when the whole area is green, and the map shows it.

## Behaviour

- **Searched (green).** Each time the car stands still and looks, the floor its camera can see (a wedge 55 degrees wide and
  `look_range_cm` deep, 120 by default) is marked, in cells of 20 cm. A turn of the search adds a wedge each, so a full turn is a disc.
  It stays marked for the whole run.
- **Balls seen (blue).** Every ball in every picture taken while the car stands still gets an estimated place; one near an old
  estimate (within 15 cm, or as far as the two estimates are unsure together) is the same ball and sharpens it. Its circle shows how unsure it is: 10% of its
  distance with calibrated camera distances, 20% without. A remembered ball is forgotten when it is picked up, when it is left beside
  the goal area or out of reach, or when the car looks at its place from within 80 cm, three pictures in a row, and sees nothing. A pick also lets the floor within 35 cm of the claw count as not searched again, as two balls near each other can have been one estimate.
- **Using it.** After a pick is delivered, or when an approach ends with no more balls: the nearest remembered ball first: the car
  drives to a place 70 cm from it, facing it 20 degrees to one side, and makes the normal approach, with three search turns only;
  finding nothing there forgets the ball. With none remembered, the nearest place from which most unsearched cells (at least 6) are
  within the camera's reach. Nothing left to search: the run ends as "no more balls". Without a work area only remembered balls are
  used.
- **Map.** Searched cells green, remembered balls blue circles, over the map's other drawings, in the simulation and on the car.
- **Controls.** A tick box in the Collect window (on by default) switches the memory off to get the old search; **Forget search**
  clears it. It starts empty at every press of Collect.

## Goals and limits

- A place the car did not look at from standing still is not marked: pictures while driving are blurred and lag the pose.
- The positions are rough (the camera's distance, the car's own drift): the car looks again when it arrives and forgets a ball that is
  not there.
- Obstacles' red lines and the goal and work area limits are respected as before: the ways go through the existing travel.
- Non-goals: remembering between runs, balls the camera never saw.

## Built as

`helpers/search_memory.py` (cells, wedges, balls, choosing the next place; no screen code), the Collect window's use of it
(`_remember`, `_next_target`, the tick box and button), the map's drawing, `look_range_cm` in `calibration/approach.json`.
