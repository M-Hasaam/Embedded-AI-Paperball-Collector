"""Everything the car keeps to, asked about in one place: the goal area it stays out of, the work area it stays in and the red
lines where it saw obstacles. No screen or Bluetooth code."""
import math

from helpers import obstacles

from helpers.goal_area import allowed_drive, forward, heading_to, in_goal, keepout, release_pose, way_round
from helpers.sim_world import overlap
from helpers.work_area import inset

GOAL_MARGIN_CM = 8.0          # a ball judged this close outside the goal area counts as in it (the estimate is rough)
BACK_OFF_CM = 6.0             # the car backs off this far after releasing: the release place must leave room for that
TRY_EVERY_DEG = 15            # looking for a release place round the goal area
SOLID_SPARE_CM = 1.0          # the car's body stays this far off a known obstacle
CLAMP_SPARE_CM = 3.0          # a place moved out of the goal area is put this far beyond its keep-out (the car stops a little off)


def body_at(x, y, heading, dims, spare=SOLID_SPARE_CM):
    """The four corners of the car's body standing there, `spare` cm bigger all round."""
    fx, fy = forward(heading)
    long, wide = dims.length / 2.0 + spare, dims.width / 2.0 + spare
    return [(x + fx * a * long + fy * s * wide, y + fy * a * long - fx * s * wide)
            for a, s in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


class Fence:
    floor = None                 # callable(place): with a drop point outside the arena, what is not on the arena is left alone
    solids = ()                  # obstacles whose places are known (an arena's), each a list of corners on the map
    releases = ()                # the only places to release from (an arena's lines into its goal node): (x, y, heading)

    def __init__(self, dims, goal=None, area=None, marks=()):
        self.dims, self.goal, self.area, self.marks = dims, goal, area, marks

    def allowed_drive(self, pose, cm):
        """How much of a straight drive of `cm` (negative = backward) the car may make."""
        most = cm
        if self.goal is not None:
            most = min(most, allowed_drive(pose, cm, self.goal, self.dims), key=abs)
        if self.area is not None:
            most = min(most, self.area.allowed_drive(pose, cm, self.dims), key=abs)
        if self.marks:
            most = min(most, obstacles.allowed_drive(self.marks, pose, cm, self.dims), key=abs)
        if self.solids:
            most = min(most, self._short_of_solids(pose, cm), key=abs)
        return most

    def limited_by(self, pose, cm):
        """What cuts a drive of `cm` from `pose` shortest, in words for the log."""
        parts = []
        if self.goal is not None:
            parts.append((abs(allowed_drive(pose, cm, self.goal, self.dims)), "the goal area"))
        if self.area is not None:
            parts.append((abs(self.area.allowed_drive(pose, cm, self.dims)), "the work area's edge"))
        if self.marks:
            parts.append((abs(obstacles.allowed_drive(self.marks, pose, cm, self.dims)), "a seen obstacle (red line)"))
        if self.solids:
            parts.append((abs(self._short_of_solids(pose, cm)), "a listed obstacle"))
        return min(parts)[1] if parts else "nothing"

    def _short_of_solids(self, pose, cm):
        """How much of a straight drive keeps the car's body off the known obstacles, checked every 2 cm."""
        x, y, heading = pose
        fx, fy = forward(heading)
        long, wide = self.dims.length / 2.0 + SOLID_SPARE_CM, self.dims.width / 2.0 + SOLID_SPARE_CM
        sign, gone = (1.0 if cm >= 0 else -1.0), 0.0
        while gone < abs(cm):
            ahead = min(gone + 2.0, abs(cm))
            cx, cy = x + fx * ahead * sign, y + fy * ahead * sign
            body = [(cx + fx * a * long + fy * s * wide, cy + fy * a * long - fx * s * wide)
                    for a, s in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            if any(overlap(body, solid) for solid in self.solids):
                return sign * gone
            gone = ahead
        return cm

    def hides(self, place, pose=None):
        """Is a ball judged to be at this map place one to leave alone: delivered already, outside the work area, or - seen from
        `pose` - behind an obstacle?"""
        if self.goal is not None and in_goal(self.goal, *place, margin=GOAL_MARGIN_CM):
            return True
        if pose is not None and self.marks and obstacles.blocks(self.marks, pose[:2], place, self.dims):
            return True
        if self.floor is not None and not self.floor(place):
            return True
        return self.area is not None and not self.area.contains(place)

    def _stands(self, place):
        return self.area is None or self.area.contains(place, inset(self.dims))

    def _in_goal(self, place):
        """Would the car, turning about this place, reach into the goal area?"""
        goal = self.goal
        return goal is not None and math.hypot(place[0] - goal.x, place[1] - goal.y) < keepout(goal, self.dims) - 0.5

    def clamp(self, place):
        """The nearest place the car may drive to; None when the goal area and the work area leave none by it."""
        wanted = tuple(place)
        if self._in_goal(place):
            # out to the keep-out and a little beyond it: a car that stops a centimetre short, or turns on the spot there, must not
            # reach into the circle with a corner
            ux, uy = place[0] - self.goal.x, place[1] - self.goal.y
            away = math.hypot(ux, uy)
            if away < 1e-6:
                ux, uy, away = 0.0, -1.0, 1.0
            radius = keepout(self.goal, self.dims) + CLAMP_SPARE_CM
            place = (self.goal.x + ux / away * radius, self.goal.y + uy / away * radius)
        if self.area is None:
            return tuple(place)
        place = self.area.clamp(place, self.dims)
        if not self._in_goal(place):
            return place
        goal, radius = self.goal, keepout(self.goal, self.dims)           # the work area pulled it back in: round the circle
        ring = [(goal.x + radius * math.cos(math.radians(a)), goal.y + radius * math.sin(math.radians(a)))
                for a in range(0, 360, 3)]
        return min((p for p in ring if self._stands(p)), key=lambda p: math.dist(p, wanted), default=None)

    def way(self, start, end):
        """The places to go by from `start` to `end`: none when the straight way is clear, None when there is no way round the
        goal area that stays inside the work area."""
        if self.goal is None:
            return []
        if self._in_goal(end):
            return None
        return way_round(start, end, self.goal, self.dims, None if self.area is None else self._stands)

    def release_pose(self, pose):
        """Where to stand to release into the goal area, coming from `pose`: on the car's side if the work area allows, else the
        nearest place round the circle that it does, with room to back off. None when there is none."""
        goal = self.goal
        if self.releases:
            return min(self.releases, key=lambda place: math.dist(place[:2], pose[:2]))
        x, y, heading = release_pose(pose, goal, self.dims)
        first = math.atan2(y - goal.y, x - goal.x)
        radius = keepout(goal, self.dims)
        for step in range(0, 180 // TRY_EVERY_DEG + 1):
            for side in (1, -1):
                angle = first + side * math.radians(step * TRY_EVERY_DEG)
                ux, uy = math.cos(angle), math.sin(angle)
                place = (goal.x + ux * radius, goal.y + uy * radius)
                backed = (goal.x + ux * (radius + BACK_OFF_CM), goal.y + uy * (radius + BACK_OFF_CM))
                if step == 0 and self.area is None:
                    return x, y, heading
                if self._stands(place) and self._stands(backed):
                    return place[0], place[1], heading_to(place, (goal.x, goal.y))
        return None


def fence_of(app):
    """The dashboard's fence as things stand; None when there is nothing to keep to."""
    goal, area = getattr(app, "goal", None), getattr(app, "work_area", None)
    marks = getattr(getattr(app, "tracker", None), "obstacles", None)
    marks = marks if isinstance(marks, list) else []
    if goal is None and area is None and not marks:
        return None
    fence = Fence(app.dims, goal, area, marks)
    if getattr(app, "arena_on", False) and app.arena_site.ready:
        fence.solids = app.arena_site.obstacles_map()
        fence.releases = app.arena_site.release_places()
        site = app.arena_site
        if getattr(site, "drop", None) is not None:
            def on_floor(place):
                x, y = site.from_map(place)
                return -5.0 <= x <= site.arena.width + 5.0 and -5.0 <= y <= site.arena.length + 5.0
            fence.floor = on_floor
    return fence
