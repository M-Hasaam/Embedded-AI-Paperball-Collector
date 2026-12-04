# One-window dashboard with tabs (real car)

## Intent
The real dashboard opens Collect, Moves, Path map and Pulse chart as separate windows, each showing all its controls at once.
Put them in one window as tabs, and show settings as one-line summaries with an Edit button, so the first view is uncluttered.

## Goals
- One window. Tabs: **Drive** (today's first page), **Collect**, **Path**, **Moves**, **Pulse**.
- Always visible, whichever tab is open: camera picture, front distance, heading, wheel distances, connection badges, STOP.
- Each group of settings is one summary line plus **Edit…**, which opens the existing controls.
- Fits 1366 x 768 and larger, with nothing squeezed or clipped.

## Non-goals
- No change to how the car drives, collects or records moves, or to any saved file.
- The simulation window (`--sim`) stays as it is.
- No new settings.

## Anti-goals
- STOP hidden, scrolled away or on one tab only.
- The pulse chart holding the USB port (COM14) when nobody asked: that blocks flashing.

## Approaches
| Option | Gain | Trade-off |
|---|---|---|
| **A. Tabs and an always-visible driving area (chosen)** | one window, fits a laptop, STOP always there | map and Moves cannot be seen together |
| B. Copy the simulation's three columns | map, camera, Collect at once | crowded; Moves and Pulse still need a place |
| C. Keep separate windows, compact each | smallest change | the windows still have to be juggled |

## Design
```
header : LitterVision   [Drive][Collect][Path][Moves][Pulse]   [Run simulation]   CAR  CAM
left   : camera / distance, heading, wheels / STOP
right  : the selected tab
```
- **STOP** does what ABORT and Collect's STOP do today: stops the car, the running path, Collect and a playing move.
- **Drive** holds today's right column (drive, arm sliders, speeds, motion).
- **Collect, Path** reuse the `host=` mode these two already have for the simulation.
- **Moves, Pulse** gain the same `host=` mode.
- A tab is built the first time it is opened, then kept: switching tabs never stops or resets what is running.
- **Pulse** reads the port only between its **Start** and **Stop** buttons. Leaving the tab does not stop it; the tab's
  name shows that it is reading.
- **Compact groups:** Collect (take-to and goal; pick and release moves; memory and search), Path (drive settings; goal and
  work area; arena). Run buttons, status and logs are never folded away. Search and speed values keep the existing
  Edit settings window.

## Order of work
On a new branch from `arena-graph-search`, each step leaving the dashboard usable and its tests passing:
1. Tab bar and the always-visible area; Drive tab.
2. Collect tab. 3. Path tab. 4. Moves tab. 5. Pulse tab with Start/Stop.
6. Fold the settings groups.

## Left to the builder
Exact widths, the wording of summary lines, and where each existing button lands inside its tab.
