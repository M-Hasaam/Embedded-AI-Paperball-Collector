"""The rectangle the car is to work in, which it never leaves. No screen or Bluetooth code.

The area is fixed to the place the car starts from: its length runs the way the car then faces, the car stands centred across it,
START_IN_CM in from the near edge. Places are on the path map (cm; heading in degrees, + = left, 0 = +y). Inside the area they are
(along, across): along from the near edge, across from the centre line, + = to the right.

The body stays inside whatever way the car faces as long as the point it turns about stays `inset` from every edge.
"""
import json
import math
from dataclasses import dataclass
from pathlib import Path

from helpers.goal_area import forward, in_frame

LENGTH_CM, WIDTH_CM = 600.0, 400.0
START_IN_CM = 30.0              # the car's turning point starts this far in from the near edge
MARGIN_CM = 5.0                 # no part of the body comes closer to an edge than this
SPOT_SPACING_CM = 150.0         # search spots are no farther apart: the camera makes out balls about this far
MOST_CM = 2000.0
SIDEWAYS_CM = 2.0               # a drive moving no more than this toward an edge, all of it, is not held back by that edge


def inset(dims):
    """How far from every edge the car's turning point stays."""
    return math.hypot(dims.length / 2.0, dims.width / 2.0) + MARGIN_CM


@dataclass(frozen=True)
class WorkArea:
    x: float = 0.0              # the place and heading the car started with
    y: float = 0.0
    heading: float = 0.0
    length: float = LENGTH_CM
    width: float = WIDTH_CM

    # -- places --
    def local(self, point):
        """(along, across) of a map place."""
        across, ahead = in_frame(point, (self.x, self.y, self.heading))
        return ahead + START_IN_CM, across

    def to_map(self, along, across):
        fx, fy = forward(self.heading)
        ahead = along - START_IN_CM
        return self.x + fx * ahead + fy * across, self.y + fy * ahead - fx * across

    def corners(self):
        half = self.width / 2.0
        return [self.to_map(along, across) for along, across in
                ((0.0, -half), (0.0, half), (self.length, half), (self.length, -half))]

    def contains(self, point, inset=0.0):
        along, across = self.local(point)
        return (inset - 1e-9 <= along <= self.length - inset + 1e-9) and abs(across) <= self.width / 2.0 - inset + 1e-9

    def holds_goal(self, goal):
        """Does the whole goal circle lie inside?"""
        return self.contains((goal.x, goal.y), goal.radius)

    def too_small(self, dims):
        return min(self.length, self.width) < 2.0 * inset(dims) + 10.0

    # -- the car --
    def body_inside(self, pose, dims):
        """Is every corner of the car's body at least the margin inside?"""
        x, y, heading = pose
        fx, fy = forward(heading)
        return all(self.contains((x + fx * a * dims.length / 2.0 + fy * s * dims.width / 2.0,
                                  y + fy * a * dims.length / 2.0 - fx * s * dims.width / 2.0), MARGIN_CM)
                   for a in (-1, 1) for s in (-1, 1))

    def allowed_drive(self, pose, cm, dims):
        """How much of a straight drive of `cm` (negative = backward) keeps the car's turning point `inset` inside. A car that
        is already outside that may drive back toward it, never farther out."""
        along, across = self.local(pose[:2])
        turned = math.radians(pose[2] - self.heading)
        sign = 1.0 if cm >= 0 else -1.0
        room, half = inset(dims), self.width / 2.0
        most = abs(cm)
        for place, speed, low, high in ((along, math.cos(turned) * sign, room, self.length - room),
                                        (across, -math.sin(turned) * sign, room - half, half - room)):
            if abs(speed * cm) <= SIDEWAYS_CM:                     # (nearly along it: or a car a little past it could not back up)
                continue
            ahead_of_it = high if speed > 0 else low               # the edge this drive is heading for
            reach = (ahead_of_it - place) / speed                   # negative when already past it and going on
            most = min(most, max(reach, 0.0))
        return cm if most >= abs(cm) else sign * most

    def clamp(self, point, dims):
        """The nearest place the car's turning point may be."""
        if self.contains(point, inset(dims)):
            return tuple(point)
        along, across = self.local(point)
        room, half = inset(dims), self.width / 2.0
        along = min(max(along, room), max(room, self.length - room))
        across = min(max(across, min(0.0, room - half)), max(0.0, half - room))
        return self.to_map(along, across)

    def search_spots(self, dims):
        """Places to look round from, so that the whole area is within the camera's reach of one: the middles of a grid."""
        rows, columns = math.ceil(self.length / SPOT_SPACING_CM), math.ceil(self.width / SPOT_SPACING_CM)
        return [self.clamp(self.to_map((i + 0.5) * self.length / rows, (j + 0.5) * self.width / columns - self.width / 2.0), dims)
                for i in range(rows) for j in range(columns)]


def load_area_settings(path):
    """(on, length, width) as last saved; None when there is no file or it cannot be understood."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        on, length, width = bool(data["on"]), float(data["length"]), float(data["width"])
    except (OSError, ValueError, TypeError, KeyError):
        return None
    return (on, length, width) if 0 < length <= MOST_CM and 0 < width <= MOST_CM else None


def save_area_settings(path, on, length, width):
    Path(path).write_text(json.dumps({"on": bool(on), "length": length, "width": width}, indent=2) + "\n", encoding="utf-8")
