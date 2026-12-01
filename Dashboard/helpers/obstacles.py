"""The red lines: where the front sensor saw an obstacle, and keeping clear of them. No screen or Bluetooth code.

A red line is the path map's [x, y, heading]: a short wall across the way the car was facing when it saw it. Only the near face is
known, not how deep the thing is.
"""
import math

from helpers.goal_area import forward

WIDE_CM = 20.0              # how wide a red line counts when keeping clear of it
SIDE_SPARE_CM = 3.0         # a straight way closer to a line than half the car's width and this is blocked
CORNER_SPARE_CM = 1.0       # the turning point stays this much farther off than the car's corners reach
STEP_CM = 1.0


def segment(mark):
    """The two ends of a red line."""
    x, y, heading = mark[:3]
    fx, fy = forward(heading)
    half = WIDE_CM / 2.0
    return (x - fy * half, y + fx * half), (x + fy * half, y - fx * half)


def point_to(p, a, b):
    """The distance from the place p to the straight stretch a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def cross(a, b, c, d):
    """Do the straight stretches a-b and c-d cross?"""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def between(a, b, c, d):
    """The distance between the straight stretches a-b and c-d."""
    if cross(a, b, c, d):
        return 0.0
    return min(point_to(a, c, d), point_to(b, c, d), point_to(c, a, b), point_to(d, a, b))


def blocks(marks, a, b, dims):
    """Would driving straight from a to b run the car into a red line?"""
    clear = dims.width / 2.0 + SIDE_SPARE_CM
    return any(between(a, b, *segment(mark)) < clear for mark in marks)


def allowed_drive(marks, pose, cm, dims):
    """How much of a straight drive (signed cm) keeps the car clear of every red line. Driving away is always allowed."""
    if not marks or not cm:
        return cm
    x, y, heading = pose
    fx, fy = forward(heading)
    sign = 1.0 if cm > 0 else -1.0
    clear = math.hypot(dims.length / 2.0, dims.width / 2.0) + CORNER_SPARE_CM
    ends = [segment(mark) for mark in marks]
    before = [point_to((x, y), *end) for end in ends]
    done = 0.0
    while done < abs(cm) - 1e-9:
        at = min(done + STEP_CM, abs(cm))
        place = (x + fx * sign * at, y + fy * sign * at)
        now = [point_to(place, *end) for end in ends]
        if any(d < clear and d < last - 1e-9 for d, last in zip(now, before)):
            return sign * done
        done, before = at, now
    return cm
