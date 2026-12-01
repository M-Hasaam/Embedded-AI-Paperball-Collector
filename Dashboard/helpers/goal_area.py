"""The circle the balls are released into, and keeping the car's body out of it.

Places are on the path map (cm, as PathTracker keeps them): a pose is (x, y, heading), the heading in degrees with + = to the left
and 0 = +y. The car's body stays outside the circle as long as the point it turns about stays `keepout` from the centre; only the
claw, which sticks out in front, reaches over the edge.
"""
import math
from dataclasses import dataclass

GAP_CM = 2.0                 # the car's front stops this far outside the circle
CORNER_SPARE_CM = 0.2        # and its corners, swinging round, at least this far
RING_OUT_CM = 10.0           # the way round runs this far outside the keep-out
ARC_STEP_DEG = 45.0
ON_EDGE_CM = 0.5             # this little inside the keep-out is still "on it"
LEG_SPARE_CM = 3.0           # a way that is planned passes this much outside the keep-out, for the car's drives are not exact
HIT_MARGIN_CM = 3.0          # a sensor echo this close outside the circle is taken to be a ball inside it


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    radius: float = 20.0


def forward(heading):
    h = math.radians(heading)
    return -math.sin(h), math.cos(h)


def heading_to(a, b):
    """The heading that points from place a to place b."""
    return math.degrees(math.atan2(-(b[0] - a[0]), b[1] - a[1]))


def in_frame(place, pose):
    """Where `place` is on a map whose (0, 0) is at `pose` and whose heading 0 is the way `pose` faces."""
    x, y, heading = pose
    fx, fy = forward(heading)
    dx, dy = place[0] - x, place[1] - y
    return dx * fy - dy * fx, dx * fx + dy * fy


def standoff(dims):
    """How far outside the circle's edge the car's turning point stays."""
    return max(dims.length / 2.0 + GAP_CM, math.hypot(dims.length / 2.0, dims.width / 2.0) + CORNER_SPARE_CM)


def keepout(goal, dims):
    return goal.radius + standoff(dims)


def drop_inside_cm(dims):
    """How far inside the circle's edge the claw reaches when the car stands at the release place."""
    return dims.claw - standoff(dims)


def in_goal(goal, x, y, margin=0.0):
    return math.hypot(x - goal.x, y - goal.y) <= goal.radius + margin


def body_inside(pose, goal, dims):
    """Is any part of the car's body over the circle?"""
    x, y, heading = pose
    fx, fy = forward(heading)
    dx, dy = goal.x - x, goal.y - y
    ahead, side = dx * fx + dy * fy, dx * -fy + dy * fx          # the centre as the car sees it
    near_ahead = max(-dims.length / 2.0, min(dims.length / 2.0, ahead))
    near_side = max(-dims.width / 2.0, min(dims.width / 2.0, side))
    return math.hypot(ahead - near_ahead, side - near_side) < goal.radius


def allowed_drive(pose, cm, goal, dims):
    """How much of a straight drive of `cm` (negative = backward) keeps the car out. A drive that leads away from the centre is
    always allowed, from inside the keep-out too."""
    x, y, heading = pose
    sign = 1.0 if cm >= 0 else -1.0
    fx, fy = forward(heading)
    dx, dy = fx * sign, fy * sign
    px, py = x - goal.x, y - goal.y
    towards = px * dx + py * dy                                   # negative = getting closer to the centre
    if towards >= -1e-9:
        return cm
    radius = keepout(goal, dims)
    away = px * px + py * py - radius * radius
    if math.hypot(px, py) <= radius:
        return 0.0
    disc = towards * towards - away
    if disc <= 0:
        return cm                                                 # passes by
    entry = -towards - math.sqrt(disc)
    return sign * entry if entry < abs(cm) else cm


def release_pose(pose, goal, dims):
    """Where to stand to release: on the keep-out, on the car's side of the circle, facing its centre."""
    x, y, heading = pose
    ux, uy = x - goal.x, y - goal.y
    away = math.hypot(ux, uy)
    if away < 1e-6:
        fx, fy = forward(heading)
        ux, uy, away = -fx, -fy, 1.0
    radius = keepout(goal, dims)
    place = (goal.x + ux / away * radius, goal.y + uy / away * radius)
    return place[0], place[1], heading_to(place, (goal.x, goal.y))


def crosses(a, b, goal, dims, spare=0.0):
    """Would driving straight from a to b take the car into the keep-out? `spare`: or closer to it than this, where neither end
    is that close already."""
    ax, ay, bx, by = a[0] - goal.x, a[1] - goal.y, b[0] - goal.x, b[1] - goal.y
    dx, dy = bx - ax, by - ay
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, -(ax * dx + ay * dy) / length))
    radius = keepout(goal, dims)
    least = radius - ON_EDGE_CM
    if spare:
        least = max(least, min(radius + spare, math.hypot(ax, ay) - ON_EDGE_CM, math.hypot(bx, by) - ON_EDGE_CM))
    return math.hypot(ax + t * dx, ay + t * dy) < least


def way_round(a, b, goal, dims, inside=None):
    """The places to go by between a and b (both outside the keep-out) so that no straight stretch enters it; empty when the
    straight way is clear. inside(place): which places may be gone by; the shorter side round is taken if all of its places may,
    else the longer, and None when neither will do."""
    if not crosses(a, b, goal, dims, LEG_SPARE_CM):
        return []
    radius = keepout(goal, dims)
    ring = max(radius + RING_OUT_CM, radius / math.cos(math.radians(ARC_STEP_DEG / 2.0)) + 1.0)
    start = math.atan2(a[1] - goal.y, a[0] - goal.x)
    shorter = (math.atan2(b[1] - goal.y, b[0] - goal.x) - start + math.pi) % (2.0 * math.pi) - math.pi
    for sweep in (shorter, shorter - math.copysign(2.0 * math.pi, shorter)):
        out = _round(a, b, goal, dims, ring, start, sweep)
        if inside is None or all(inside(place) for place in out):
            return out
    return None


def _round(a, b, goal, dims, ring, start, sweep):
    """The places of the way round that goes `sweep` radians round the circle from a's side."""
    steps = max(1, math.ceil(abs(sweep) / math.radians(ARC_STEP_DEG)))
    arc = [(goal.x + ring * math.cos(start + sweep * i / steps), goal.y + ring * math.sin(start + sweep * i / steps))
           for i in range(steps + 1)]
    path = [a, *arc, b]
    out, here = [], 0
    while here < len(path) - 1:
        there = next((j for j in range(len(path) - 1, here + 1, -1)
                      if not crosses(path[here], path[j], goal, dims, LEG_SPARE_CM)), here + 1)
        if there < len(path) - 1:
            out.append(path[there])
        here = there
    return out


def reading_outside_goal(pose, cm, goal, dims):
    """The distance ahead, or None when what echoed lies in the goal circle (a ball already delivered is not an obstacle)."""
    if cm is None:
        return None
    x, y, heading = pose
    fx, fy = forward(heading)
    reach = dims.ultrasonic + cm
    return None if in_goal(goal, x + fx * reach, y + fy * reach, HIT_MARGIN_CM) else cm
