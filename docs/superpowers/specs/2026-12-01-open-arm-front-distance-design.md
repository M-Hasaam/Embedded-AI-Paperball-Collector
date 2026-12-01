# Front distance with the arm reached down

Status: approved ("both": shown and used by the safety stops). Branch: `master`.

## Why

With the arm reached down, the ultrasonic sensor reads a constant 2 to 3 cm: it sees the arm. The gripper sensor sits
8 cm ahead of it (measured) and looks past.

## Behaviour

With the shoulder at 140 degrees or more:

| Gripper sensor | Front distance |
|---|---|
| Reads a distance | reading + 8 cm |
| Out of range | nothing ahead |
| 80 mm or less | holding: not an obstacle |
| No fresh reading | the ultrasonic, as before |

Otherwise the ultrasonic. This distance is the card's main value and what hand driving and path driving stop for. The
card's title row shows both sensors' own readings, and a line beside the main value says which one it comes from.
Collect's aiming and the move logs keep the raw ultrasonic.

## Limits

- The gripper sensor's view is narrow: it can miss what is off to the side.
- An object already 80 mm or less from the sensor when the arm reaches down counts as held.
- The car's buzzer still follows the ultrasonic (firmware, unchanged).
