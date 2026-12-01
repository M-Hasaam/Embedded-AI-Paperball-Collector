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


class SimWorld:
    def __init__(self, dims=CarDims(), seed=1, perfect=False):
        self.dims, self.perfect = dims, perfect
        self.random = random.Random(seed)
        self.x = self.y = self.h = 0.0
        self.balls = []                      # [x, y] of every ball on the floor
        self.goal = None                     # goal_area.Goal, only to keep random balls out of it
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
        for ball in self.balls:
            away = math.dist(sensor, ball)
            off = (heading_to(sensor, ball) - self.h + 180.0) % 360.0 - 180.0
            if away > 0 and abs(off) <= SENSOR_CONE_DEG:
                seen.append(away)
        return min(seen, default=None)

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
        self.x = self.y = self.h = self._yaw_zero = 0.0

    def place_random(self, n, area=120.0):
        """Scatter `n` more balls around the car, clear of it, of each other and of the goal."""
        placed = 0
        for _ in range(5000):
            if placed == n:
                return
            ball = [self.x + self.random.uniform(-area, area), self.y + self.random.uniform(-area, area)]
            if (math.dist(ball, (self.x, self.y)) < 35.0 or any(math.dist(ball, other) < 15.0 for other in self.balls)
                    or (self.goal is not None and in_goal(self.goal, *ball, margin=5.0))):
                continue
            self.balls.append(ball)
            placed += 1
