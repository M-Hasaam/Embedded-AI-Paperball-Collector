"""What Collect has searched, and where it has seen balls. No screen or Bluetooth code, so tests drive it by hand.

  cells   the floor the camera has looked at, in squares of CELL_CM on the path map: green on the map
  balls   the balls it has seen, each with an estimated place and how unsure that is: blue circles on the map

A look is one picture taken while the car stands still (pictures while it drives are blurred and lag its pose). It marks the wedge of
floor the camera sees, and notes every ball in it. A ball is forgotten when it is picked, must be left alone, or is not there when
the car looks at its place from near.
"""
import math
from dataclasses import dataclass

from helpers.calibration import load_approach
from helpers.goal_area import forward, heading_to
from helpers.obstacles import cross
from helpers.work_area import inset

CELL_CM = 20.0
LISTED_SPARE_CM = 12.0          # a reading this much short of a listed obstacle is still taken to be of it
LOOK_RANGE_CM = load_approach()["look_range_cm"]     # how far ahead of the camera a look marks (a ball farther off is not reliably
#                                                      made out); in calibration/approach.json
SURE_RANGE_CM = 80.0            # a ball not in the picture only counts as gone when the camera looks at its place from this near
MISSES = 3                      # ... in this many pictures in a row
MERGE_CM = 15.0                 # a ball this near an old estimate (or as near as the two are unsure together) is that ball
MIN_SPREAD_CM = 6.0
SURE_SPREAD, ROUGH_SPREAD = 0.10, 0.20     # how unsure an estimate is, as a share of the distance: calibrated camera, or not
MOVING_NEAR_CM = 40.0              # from a driving car, nothing nearer than this is noted or marked
MOVING_SPREAD, MOVING_MIN_SPREAD_CM = 1.6, 12.0     # a picture taken while the car drives: the pose it was taken from is less sure
PICKED_CM = 40.0                # a pick forgets the ball this near the claw ...
REOPEN_CM = 35.0                # ... and searches the floor this near it again: a ball that was taken for it is still there
VIEW_CM = 70.0                  # a remembered ball is approached from this far
VIEW_TURN_DEG = -20.0           # facing this far to the right of it: it is in view, and the search turns to the left sweep across it
MIN_GAIN_CELLS = 6              # a place to search from must have at least this many unsearched cells within reach
SPOT_STEP_CM = 100.0            # the places looked from are on a grid this fine
COST_CELLS_PER_CM = 1.0 / CELL_CM     # driving 20 cm costs as much as one cell is worth


@dataclass
class Ball:
    x: float
    y: float
    spread: float               # how unsure its place is, cm
    seen: int = 1               # pictures that showed it
    missed: int = 0             # pictures in a row, from near, that did not

    @property
    def place(self):
        return (self.x, self.y)


class SearchMemory:
    def __init__(self, cell_cm=CELL_CM, look_range_cm=LOOK_RANGE_CM):
        self.cell_cm, self.look_range_cm = cell_cm, look_range_cm
        self.cells = set()                  # (i, j) of every searched cell
        self.standing_only = False          # True: a look from a moving car notes balls but marks no floor as searched
        self.solids = ()                    # obstacles whose places are known: they hide what is behind them
        self.floor = None                   # callable(place): only places it is true for are ever marked
        self.balls = []

    def forget(self):
        self.cells, self.balls = set(), []

    # -- cells --
    def cell_of(self, x, y):
        return (math.floor(x / self.cell_cm), math.floor(y / self.cell_cm))

    def center(self, cell):
        return ((cell[0] + 0.5) * self.cell_cm, (cell[1] + 0.5) * self.cell_cm)

    def _wedge(self, camera, heading, dims, least=0.0, reach=None):
        """The cells whose middle is within reach (and at least `least` away) and within the view of a camera at `camera` facing
        `heading`."""
        fx, fy = forward(heading)
        half, reach = math.radians(dims.fov / 2.0), self.look_range_cm if reach is None else reach
        low, high = self.cell_of(camera[0] - reach, camera[1] - reach), self.cell_of(camera[0] + reach, camera[1] + reach)
        for i in range(low[0], high[0] + 1):
            for j in range(low[1], high[1] + 1):
                cx, cy = self.center((i, j))
                dx, dy = cx - camera[0], cy - camera[1]
                away = math.hypot(dx, dy)
                if away > reach or away < least:
                    continue
                if away <= self.cell_cm or math.acos(max(-1.0, min(1.0, (dx * fx + dy * fy) / away))) <= half:
                    yield (i, j)

    def area_cells(self, area):
        """The middles of the cells that lie inside the work area."""
        corners = area.corners()
        low = self.cell_of(min(c[0] for c in corners), min(c[1] for c in corners))
        high = self.cell_of(max(c[0] for c in corners), max(c[1] for c in corners))
        out = []
        for i in range(low[0], high[0] + 1):
            for j in range(low[1], high[1] + 1):
                if area.contains(self.center((i, j))):
                    out.append((i, j))
        return out

    def coverage(self, area):
        """How much of the work area is searched, 0 to 1."""
        if area is None:
            return 0.0
        cells = self.area_cells(area)
        return sum(1 for c in cells if c in self.cells) / len(cells) if cells else 0.0

    # -- a look --
    def look(self, pose, dims, places, hides=None, moving=False, sight_cm=None):
        """One picture taken with the car standing still at `pose`. places: [(x, y, ahead_cm, sure)], every ball in it: its
        estimated place on the map, how far ahead of the camera it is, and whether that comes from the calibrated camera.
        hides(place): True for a place that is to be left alone (a ball there is forgotten).
        moving: the car was driving (towards a ball, or with one to the goal): the floor it shows is marked searched except right by
        the camera (balls that near are not noted from a driving car), the balls in it are noted with their places less sure, and a
        ball that is not in it is not counted as missing.
        sight_cm: how far from the camera the distance sensor says something stands: the floor beyond it was not seen."""
        x, y, heading = pose
        fx, fy = forward(heading)
        camera = (x + fx * dims.camera, y + fy * dims.camera)
        # known obstacles say what is hidden: better than one reading straight ahead. But a reading well short of them is of
        # something not listed (a temporary obstacle): the floor beyond it was not seen either
        if self.solids and sight_cm is not None and self._listed_at(camera, (fx, fy), sight_cm + LISTED_SPARE_CM):
            sight_cm = None
        reach = self.look_range_cm if sight_cm is None else max(0.0, min(self.look_range_cm, sight_cm))
        if not (moving and self.standing_only):
            self.cells.update(cell for cell in self._wedge(camera, heading, dims, MOVING_NEAR_CM if moving else 0.0, reach)
                              if (self.floor is None or self.floor(self.center(cell))) and self.sees(camera, self.center(cell)))
        found = set()
        for bx, by, ahead, sure in places:
            spread = max(MIN_SPREAD_CM, (SURE_SPREAD if sure else ROUGH_SPREAD) * ahead)
            if moving:
                spread = max(MOVING_MIN_SPREAD_CM, spread * MOVING_SPREAD)
            ball = self._same(bx, by, spread, found)      # two in one picture are two balls
            if ball is None:
                ball = Ball(bx, by, spread)
                self.balls.append(ball)
            else:
                w_old, w_new = 1.0 / ball.spread ** 2, 1.0 / spread ** 2
                ball.x = (ball.x * w_old + bx * w_new) / (w_old + w_new)
                ball.y = (ball.y * w_old + by * w_new) / (w_old + w_new)
                ball.spread = 1.0 / math.sqrt(w_old + w_new)
                ball.seen += 1
            ball.missed = 0
            found.add(id(ball))
        half = math.radians(dims.fov / 2.0)
        for ball in list(self.balls):
            if hides is not None and hides(ball.place):
                self.balls.remove(ball)
                continue
            if id(ball) in found or moving:
                continue
            dx, dy = ball.x - camera[0], ball.y - camera[1]
            away = math.hypot(dx, dy)
            if 10.0 <= away <= min(SURE_RANGE_CM, reach) and self.sees(camera, ball.place) and math.acos(max(-1.0, min(1.0, (dx * fx + dy * fy) / away))) <= half * 0.9:
                ball.missed += 1                       # looked at from near and not there
                if ball.missed >= MISSES:
                    self.balls.remove(ball)

    def _listed_at(self, camera, ahead, cm):
        """Does a listed obstacle stand within `cm` of the camera, straight ahead of it?"""
        return not self.sees(camera, (camera[0] + ahead[0] * cm, camera[1] + ahead[1] * cm))

    def sees(self, camera, place):
        """Is the straight line from the camera to the place clear of the known obstacles (and the place not under one)?"""
        for corners in self.solids:
            sides = list(zip(corners, corners[1:] + corners[:1]))
            if any(cross(camera, place, a, b) for a, b in sides):
                return False
            turns = [(b[0] - a[0]) * (place[1] - a[1]) - (b[1] - a[1]) * (place[0] - a[0]) for a, b in sides]
            if all(t >= 0 for t in turns) or all(t <= 0 for t in turns):          # inside it (obstacles are convex)
                return False
        return True

    def _same(self, x, y, spread, taken=()):
        best = None
        for ball in self.balls:
            if id(ball) in taken:
                continue
            away = math.hypot(ball.x - x, ball.y - y)
            if away <= max(MERGE_CM, math.hypot(ball.spread, spread)) and (best is None or away < best[0]):
                best = (away, ball)
        return None if best is None else best[1]

    # -- using it --
    def picked(self, place, radius=PICKED_CM, still_there=()):
        """A ball was picked up at `place` (where the claw is): forget the one nearest it, and let the floor round it count as not
        searched: two balls near each other can have been one estimate. Returns the ball forgotten, or None.
        still_there: the places of the balls the camera sees after the pick. Their circles are put there first and are not the one
        forgotten: rough estimates cannot say which of two balls was taken, the picture can."""
        self.unmark_disc(place[0], place[1], REOPEN_CM)
        lying = set()
        for x, y in still_there:
            ball = min((b for b in self.balls if id(b) not in lying and math.hypot(b.x - x, b.y - y) <= PICKED_CM),
                       key=lambda b: math.hypot(b.x - x, b.y - y), default=None)
            if ball is None:
                ball = Ball(x, y, MIN_SPREAD_CM)
                self.balls.append(ball)
            lying.add(id(ball))
            ball.x, ball.y, ball.spread, ball.missed = x, y, MIN_SPREAD_CM, 0
        gone = min((b for b in self.balls if id(b) not in lying), key=lambda b: math.hypot(b.x - place[0], b.y - place[1]),
                   default=None)
        if gone is None or math.hypot(gone.x - place[0], gone.y - place[1]) > radius:
            return None
        self.balls.remove(gone)
        return gone

    def forget_near(self, place, radius):
        """Forget the ball nearest `place` if it is within `radius` of it; returns it, or None."""
        ball = self.nearest_ball(place)
        if ball is None or math.hypot(ball.x - place[0], ball.y - place[1]) > radius:
            return None
        self.balls.remove(ball)
        return ball

    def mark_disc(self, x, y, radius):
        """Count the floor within `radius` of a place as searched (a place that cannot be got to need not be tried again)."""
        self.cells.update(self._disc(x, y, radius))

    def unmark_disc(self, x, y, radius):
        self.cells.difference_update(self._disc(x, y, radius))

    def _disc(self, x, y, radius):
        low, high = self.cell_of(x - radius, y - radius), self.cell_of(x + radius, y + radius)
        return [(i, j) for i in range(low[0], high[0] + 1) for j in range(low[1], high[1] + 1)
                if math.hypot(self.center((i, j))[0] - x, self.center((i, j))[1] - y) <= radius]

    def drop(self, ball):
        if ball in self.balls:
            self.balls.remove(ball)

    def nearest_ball(self, place):
        return min(self.balls, key=lambda b: math.hypot(b.x - place[0], b.y - place[1]), default=None)

    def view_spot(self, ball, from_xy, distance=VIEW_CM):
        """(x, y, heading) to look for a remembered ball from: `distance` from it on the side the car comes from, facing it a little
        to one side; the car stays where it is when it is already that near."""
        away = math.hypot(from_xy[0] - ball.x, from_xy[1] - ball.y)
        if away <= distance:
            spot = (from_xy[0], from_xy[1])
        else:
            spot = (ball.x + (from_xy[0] - ball.x) * distance / away, ball.y + (from_xy[1] - ball.y) * distance / away)
        return (spot[0], spot[1], heading_to(spot, ball.place) + VIEW_TURN_DEG)

    def next_spot(self, area, dims, from_xy, valid=None):
        """(x, y, heading) of the best place to search from: the one with most unsearched floor within reach, less what the drive to it
        costs; None when no place has at least MIN_GAIN_CELLS of it (the area is searched), or there is no area. valid(place) gives the
        place the car may stand at instead, or None."""
        if area is None:
            return None
        if valid is None:
            valid = lambda place: area.clamp(place, dims)       # noqa: E731
        unsearched = [self.center(c) for c in self.area_cells(area) if c not in self.cells]
        if len(unsearched) < MIN_GAIN_CELLS:
            return None
        room = inset(dims)
        alongs = self._steps(room, area.length - room)
        acrosses = self._steps(room - area.width / 2.0, area.width / 2.0 - room)
        best = None
        for along in alongs:
            for across in acrosses:
                spot = valid(area.to_map(along, across))
                if spot is None:
                    continue
                gain = sum(1 for c in unsearched if math.hypot(c[0] - spot[0], c[1] - spot[1]) <= self.look_range_cm)
                if gain < MIN_GAIN_CELLS:
                    continue
                score = gain - math.hypot(spot[0] - from_xy[0], spot[1] - from_xy[1]) * COST_CELLS_PER_CM
                if best is None or score > best[0]:
                    best = (score, spot)
        if best is None:
            return None
        spot = best[1]
        return (spot[0], spot[1], heading_to(from_xy, spot))

    @staticmethod
    def _steps(low, high):
        if high < low:
            return [(low + high) / 2.0]
        count = max(1, math.ceil((high - low) / SPOT_STEP_CM))
        return [low + (high - low) * k / count for k in range(count + 1)]
