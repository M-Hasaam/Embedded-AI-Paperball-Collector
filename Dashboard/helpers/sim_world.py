"""The pretend car of the simulation: it takes the command strings the real car takes, moves, and reports its sensors in the text
the real car sends. Places are on the path map's frame (cm; heading in degrees, + = left, 0 = +y).

Imperfect (unless `perfect`): a drive goes a few percent too far or short and a turn stops about a degree early. The encoders and
the gyro report what the car really did, so the dashboard's map stays true: their drift is not simulated.
"""
import math
import random

from helpers.car_dims import CarDims
from helpers.front_distance import ARM_REACHED_SHOULDER
from helpers.goal_area import forward, heading_to, in_frame, in_goal
from helpers.obstacles import cross

CM_PER_S_AT_100 = 30.0
TURN_DPS = 100.0
STOPPING_S = 0.3                 # the car reports "stopping" this long after a distance drive
TRACK_CM = 13.0                  # between the wheels: how far each counts during a turn
SERVO_MIN, SERVO_MAX = (0, 80, 40, 0), (180, 180, 170, 180)       # as in AI_Car.ino
SERVO_START = (90, 120, 90, 90)
JAWS_TAKE_DEG, JAWS_DROP_DEG = 150.0, 90.0                         # closing past / opening below these takes / drops a ball
CLAW_REACH_CM = 5.0              # a ball this close to the claw point is caught
SENSOR_CONE_DEG = 10.0
ULTRASONIC_MAX_CM = 200.0
GRIPPER_MAX_MM = 1200
HOLDING_MM = 60
ARM_ECHO_CM = 2.5                # what the ultrasonic reads with the arm reached down in front of it
BLOCK_SIDES_CM = (20.0, 60.0)    # random obstacles are this long on a side
BOX_IDS = (10, 11, 12, 13)       # the goal box's ArUco markers: side A, then clockwise seen from above
BOX_SIDE_CM, BOX_MARKER_CM = 9.6, 8.0


def edges(corners):
    return list(zip(corners, corners[1:] + corners[:1]))


def inside(corners, place):
    """Is the place within this four-cornered shape (its corners in order round it)?"""
    sides = [(b[0] - a[0]) * (place[1] - a[1]) - (b[1] - a[1]) * (place[0] - a[0]) for a, b in edges(corners)]
    return all(s >= 0 for s in sides) or all(s <= 0 for s in sides)


def overlap(one, other):
    return (any(cross(a, b, c, d) for a, b in edges(one) for c, d in edges(other))
            or any(inside(other, p) for p in one) or any(inside(one, p) for p in other))


def along_ray(sensor, heading, corners):
    """How far along the ray from `sensor` the shape's near side is; None when the ray misses it."""
    if inside(corners, sensor):
        return 0.0
    dx, dy = forward(heading)
    hits = []
    for (ax, ay), (bx, by) in edges(corners):
        ex, ey = bx - ax, by - ay
        turn = dx * ey - dy * ex
        if abs(turn) < 1e-9:
            continue
        t = ((ax - sensor[0]) * ey - (ay - sensor[1]) * ex) / turn            # along the ray
        u = ((ax - sensor[0]) * dy - (ay - sensor[1]) * dx) / turn            # along the side
        if t >= 0 and -1e-9 <= u <= 1 + 1e-9:
            hits.append(t)
    return min(hits, default=None)


class SimWorld:
    def __init__(self, dims=CarDims(), seed=1, perfect=False):
        self.dims, self.perfect = dims, perfect
        self.random = random.Random(seed)
        self.x = self.y = self.h = 0.0
        self.balls = []                      # [x, y] of every ball on the floor
        self.obstacles = []                  # four corners of every rectangle standing on the floor
        self.temp_obstacles = []             # temporary obstacles added on top of the floor (not in the arena map)
        self.box = None                      # (x, y, heading side A faces): the goal box with a marker on each side
        self.markers = {}                    # {id: (x, y)}: upright wall markers, always turned to face the car
        self.touched = self.left_area = False        # the body has run into an obstacle / has left the work area
        self.goal = None                     # goal_area.Goal, only to keep random balls out of it
        self.area = None                     # work_area.WorkArea: random balls land inside it
        self.holding = False
        self.servos = dict(enumerate(float(a) for a in SERVO_START))
        self._targets = dict(self.servos)
        self._speeds = {i: 60.0 for i in self.servos}
        self.speed_pct, self.turn_pct = 100, 70
        self._manual = "S"
        self._drive_left, self._drive_cm_s = 0.0, 0.0
        self._stopping = 0.0
        self._turn_left = 0.0
        self._yaw_zero = 0.0
        self.left_cm = self.right_cm = 0.0
        self._wheel_speed = (0.0, 0.0)
        self._turn_rate = 0.0
        self._reports = 0

    # -- commands --
    def command(self, text):
        text = text.strip()
        if text in ("U", "D", "L", "R", "S"):
            self._halt()
            self._manual = text
            return
        if text == "Z":
            self._yaw_zero = self.h
            return
        if text == "E":
            self.left_cm = self.right_cm = 0.0
            return
        kind, rest = text[:1], text[1:].split()
        try:
            values = [float(v) for v in rest]
        except ValueError:
            return
        if kind == "M" and len(values) >= 2 and values[0]:
            self._halt()
            factor = 1.0 if self.perfect else self.random.uniform(0.97, 1.05)
            self._drive_left, self._drive_cm_s = values[0] * factor, CM_PER_S_AT_100 * values[1] / 100.0
        elif kind == "Y" and values:
            self._halt()
            short = 0.0 if self.perfect else self.random.uniform(0.8, 1.4)
            self._turn_left = math.copysign(max(abs(values[0]) - short, 0.0), values[0])
        elif kind == "P" and values:
            self.speed_pct = values[0]
        elif kind == "Q" and values:
            self.turn_pct = values[0]
        elif kind in ("V", "H") and len(values) >= 2 and int(values[0]) in self.servos:
            i = int(values[0])
            angle = float(min(max(values[1], SERVO_MIN[i]), SERVO_MAX[i]))
            self._targets[i] = angle
            if kind == "H":
                self.servos[i] = angle
            elif len(values) > 2:
                self._speeds[i] = values[2]

    def _halt(self):
        """Any new motion command ends whatever the wheels were doing."""
        self._manual = "S"
        self._drive_left, self._stopping, self._turn_left = 0.0, 0.0, 0.0
        self._wheel_speed, self._turn_rate = (0.0, 0.0), 0.0

    # -- time --
    def step(self, dt):
        while dt > 1e-9:
            part = min(dt, 0.05)
            self._step(part)
            dt -= part

    def _step(self, dt):
        self._wheel_speed, self._turn_rate = (0.0, 0.0), 0.0
        if self._drive_left:
            cm = math.copysign(min(abs(self._drive_left), self._drive_cm_s * dt), self._drive_left)
            self._move(cm, dt)
            self._drive_left -= cm
            if abs(self._drive_left) < 1e-6:
                self._drive_left, self._stopping = 0.0, STOPPING_S
                self._wheel_speed = (0.0, 0.0)
        elif self._stopping:
            self._stopping = max(self._stopping - dt, 0.0)
        elif self._turn_left:
            deg = math.copysign(min(abs(self._turn_left), TURN_DPS * dt), self._turn_left)
            self._turn(deg, dt)
            self._turn_left -= deg
            if abs(self._turn_left) < 1e-6:
                self._turn_left, self._turn_rate = 0.0, 0.0
                self._wheel_speed = (0.0, 0.0)
        elif self._manual in ("U", "D"):
            cm = CM_PER_S_AT_100 * self.speed_pct / 100.0 * dt
            self._move(cm if self._manual == "U" else -cm, dt)
        elif self._manual in ("L", "R"):
            deg = TURN_DPS * self.turn_pct / 100.0 * dt
            self._turn(deg if self._manual == "L" else -deg, dt)
        self._step_arm(dt)
        if self._wheel_speed != (0.0, 0.0) and (self.obstacles or self.temp_obstacles or self.box or self.area is not None):
            self._check_body()

    def body(self):
        """The four corners of the car's body."""
        fx, fy = forward(self.h)
        long, wide = self.dims.length / 2.0, self.dims.width / 2.0
        return [(self.x + fx * a * long + fy * s * wide, self.y + fy * a * long - fx * s * wide)
                for a, s in ((1, 1), (1, -1), (-1, -1), (-1, 1))]

    def _check_body(self):
        body = self.body()
        if any(overlap(body, corners) for corners in self.solids()):
            self.touched = True
        if self.area is not None and not all(self.area.contains(corner) for corner in body):
            self.left_area = True

    def _move(self, cm, dt):
        fx, fy = forward(self.h)
        self.x += fx * cm
        self.y += fy * cm
        self.left_cm += cm
        self.right_cm += cm
        self._wheel_speed = (cm / dt, cm / dt)

    def _turn(self, deg, dt):
        arc = math.radians(deg) * TRACK_CM / 2.0
        self.h += deg
        self.left_cm -= arc
        self.right_cm += arc
        self._wheel_speed = (-arc / dt, arc / dt)
        self._turn_rate = deg / dt

    def _step_arm(self, dt):
        jaws = self.servos[0]
        for i, target in self._targets.items():
            gap = target - self.servos[i]
            self.servos[i] += math.copysign(min(abs(gap), self._speeds[i] * dt), gap)
        now = self.servos[0]
        if jaws <= JAWS_TAKE_DEG < now and not self.holding and self.arm_down():
            self._take()
        elif now < JAWS_DROP_DEG <= jaws and self.holding:
            self.holding = False
            self.balls.append(list(self.claw_point()))

    def _take(self):
        claw = self.claw_point()
        near = [b for b in self.balls if math.dist(b, claw) <= CLAW_REACH_CM]
        if near:
            self.balls.remove(min(near, key=lambda b: math.dist(b, claw)))
            self.holding = True

    # -- where things are --
    def ahead(self, cm):
        """The place `cm` in front of the point the car turns about."""
        fx, fy = forward(self.h)
        return self.x + fx * cm, self.y + fy * cm

    def claw_point(self):
        return self.ahead(self.dims.claw)

    def arm_down(self):
        return self.servos[2] >= ARM_REACHED_SHOULDER

    def _nearest_ahead(self, from_cm):
        """Distance to the nearest ball in a sensor's cone, the sensor `from_cm` in front; None when there is none."""
        sensor, seen = self.ahead(from_cm), []
        for corners in self.solids():
            for off in (-SENSOR_CONE_DEG, -SENSOR_CONE_DEG / 2, 0.0, SENSOR_CONE_DEG / 2, SENSOR_CONE_DEG):
                away = along_ray(sensor, self.h + off, corners)
                if away is not None:
                    seen.append(away)
        for ball in self.balls:
            if self.hidden(sensor, ball):
                continue
            away = math.dist(sensor, ball)
            off = (heading_to(sensor, ball) - self.h + 180.0) % 360.0 - 180.0
            if away > 0 and abs(off) <= SENSOR_CONE_DEG:
                seen.append(away)
        return min(seen, default=None)

    def hidden(self, from_place, place):
        """Does an obstacle stand between these two places?"""
        return any(cross(from_place, place, a, b) for corners in self.solids() for a, b in edges(corners))

    # -- the goal box --
    def stand_box(self, x, y, heading):
        """Stand the goal box here, its side A facing `heading`."""
        self.box = (x, y, heading)

    def box_faces(self):
        """[(left corner, right corner, marker id)] of the box's sides, left and right as seen from outside that side."""
        if self.box is None:
            return []
        x, y, heading = self.box
        half, out = BOX_SIDE_CM / 2.0, []
        for turn, marker in enumerate(BOX_IDS):
            facing = heading - 90.0 * turn                      # + is counter-clockwise, so the next side is clockwise
            nx, ny = forward(facing)
            lx, ly = forward(facing - 90.0)                     # the left of someone looking at this side
            mx, my = x + nx * half, y + ny * half
            out.append(((mx + lx * half, my + ly * half), (mx - lx * half, my - ly * half), marker))
        return out

    def solids(self):
        """Everything the car and the sensor can meet: the obstacles, temporary obstacles, and the goal box."""
        blocks = self.obstacles + self.temp_obstacles
        if self.box is None:
            return blocks
        return blocks + [[corner for left, right, _ in self.box_faces()[::2] for corner in (left, right)]]

    # -- what the car sends --
    def distance_text(self):
        if self.arm_down():
            return f"{ARM_ECHO_CM:.1f}"
        away = self._nearest_ahead(self.dims.ultrasonic)
        return "-1" if away is None or away > ULTRASONIC_MAX_CM else f"{away:.1f}"

    def tof_text(self):
        if self.holding:
            return str(HOLDING_MM)
        away = self._nearest_ahead(self.dims.gripper_sensor) if self.arm_down() else None
        return "-1" if away is None or away * 10 > GRIPPER_MAX_MM else str(int(round(away * 10)))

    def mpu_text(self):
        yaw = (self.h - self._yaw_zero + 180.0) % 360.0 - 180.0
        self._reports += 1                           # a real sensor never says exactly the same twice in a row
        return f"{yaw:.1f},0.0,0.0,0.0,0.0,{self._turn_rate:.1f},0.00,0.00,{1.0 + 0.01 * (self._reports % 2):.2f}"

    def encoder_text(self):
        state = 1 if self._drive_left else 2 if self._stopping else 0
        left, right = (v + 0.0 for v in (round(self.left_cm, 1), round(self.right_cm, 1)))
        return f"{int(left)},{int(right)},{left:.1f},{right:.1f},{self._wheel_speed[0]:.1f},{self._wheel_speed[1]:.1f},{state}"

    # -- setting the floor up --
    def rebase(self):
        """Call the car's place (0, 0) and the way it faces heading 0, as the path map does when it is cleared."""
        here = (self.x, self.y, self.h)
        self.balls = [list(in_frame(ball, here)) for ball in self.balls]
        self.obstacles = [[in_frame(corner, here) for corner in corners] for corners in self.obstacles]
        self.temp_obstacles = [[in_frame(corner, here) for corner in corners] for corners in self.temp_obstacles]
        if self.box is not None:
            self.box = (*in_frame(self.box[:2], here), self.box[2] - here[2])
        self.markers = {number: in_frame(place, here) for number, place in self.markers.items()}
        self.x = self.y = self.h = self._yaw_zero = 0.0
        self.touched = self.left_area = False

    @staticmethod
    def _rect_corners(corner_a, corner_b):
        (x0, x1), (y0, y1) = sorted((corner_a[0], corner_b[0])), sorted((corner_a[1], corner_b[1]))
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def add_obstacle(self, corner_a, corner_b):
        """A rectangle between two opposite corners."""
        self.obstacles.append(self._rect_corners(corner_a, corner_b))

    def add_temp_obstacle(self, corner_a, corner_b):
        """A temporary obstacle rectangle between two opposite corners."""
        self.temp_obstacles.append(self._rect_corners(corner_a, corner_b))

    def obstacle_at(self, place):
        """The number of the obstacle at this place, else None."""
        return next((i for i, corners in enumerate(self.obstacles) if inside(corners, place)), None)

    def temp_obstacle_at(self, place):
        """The number of the temporary obstacle at this place, else None."""
        return next((i for i, corners in enumerate(self.temp_obstacles) if inside(corners, place)), None)

    def place_random_obstacles(self, n, area=150.0):
        """Stand `n` more rectangles on the work area (or near the car without one), clear of the car, the balls and the goal."""
        placed = 0
        for _ in range(5000):
            if placed == n:
                return
            across, along = self.random.uniform(*BLOCK_SIDES_CM), self.random.uniform(*BLOCK_SIDES_CM)
            if self.area is None:
                x, y = self.x + self.random.uniform(-area, area), self.y + self.random.uniform(-area, area)
            else:
                x, y = self.area.to_map(self.random.uniform(0.0, self.area.length),
                                        self.random.uniform(-self.area.width / 2.0, self.area.width / 2.0))
            corners = [(x - across / 2, y - along / 2), (x + across / 2, y - along / 2), (x + across / 2, y + along / 2),
                       (x - across / 2, y + along / 2)]
            wide = [(x - across / 2 - 15, y - along / 2 - 15), (x + across / 2 + 15, y - along / 2 - 15),
                    (x + across / 2 + 15, y + along / 2 + 15), (x - across / 2 - 15, y + along / 2 + 15)]
            if (math.dist((x, y), (self.x, self.y)) < 80.0 or any(inside(wide, ball) for ball in self.balls)
                    or (self.area is not None and not all(self.area.contains(c) for c in corners))
                    or (self.goal is not None and math.dist((x, y), (self.goal.x, self.goal.y)) < self.goal.radius + 75.0)
                    or any(overlap(wide, other) for other in self.obstacles + self.temp_obstacles)):
                continue
            self.obstacles.append(corners)
            placed += 1

    def place_random(self, n, area=120.0):
        """Scatter `n` more balls over the work area, or within `area` cm of the car without one: clear of the car, of each other
        and of the goal."""
        placed = 0
        for _ in range(5000):
            if placed == n:
                return
            if self.area is None:
                ball = [self.x + self.random.uniform(-area, area), self.y + self.random.uniform(-area, area)]
            else:
                half = self.area.width / 2.0 - 10.0
                ball = list(self.area.to_map(self.random.uniform(10.0, self.area.length - 10.0), self.random.uniform(-half, half)))
            if (math.dist(ball, (self.x, self.y)) < 35.0 or any(math.dist(ball, other) < 15.0 for other in self.balls)
                    or self.obstacle_at(ball) is not None or self.temp_obstacle_at(ball) is not None
                    or (self.goal is not None and in_goal(self.goal, *ball, margin=5.0))):
                continue
            self.balls.append(ball)
            placed += 1
