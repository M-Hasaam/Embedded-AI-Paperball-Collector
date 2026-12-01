"""Getting past an obstacle with only the front sensor: turn along it, step, turn to the target and look; step on while the way
is blocked, one step more once it is clear (the car's side must pass the corner too); give a side up for the other when it ends
in something. Like ball_approach.py this only decides things, without any screen or Bluetooth code.
"""
import math

from helpers.goal_area import heading_to

SENSOR_AHEAD_CM = 14.0


def turn_between(from_deg, to_deg):
    return (to_deg - from_deg + 180.0) % 360.0 - 180.0


class Sidestep:
    """car: position(), start_turn(deg), start_drive(cm, speed, assist), motion_active(), motion_ok(), stop(), connected().
    world: reading() -> the front distance with its time. fence(): a fence.Fence or None. target: the map place wanted."""

    STEP_CM = 25.0
    MAX_STEPS = 8                  # a side, before it is given up
    CLEAR_CM = 50.0                # nothing nearer than this toward the target = the way is clear
    SIDE_ROOM_CM = 20.0            # a step is made only with this much beyond it free
    SEEN_ALONG_CM = 100.0          # something nearer than this along a step's direction: swing that direction away ...
    SWING_DEG, MOST_SWINGS = 30.0, 2                          # ... this far at a time, at most this often a side
    SETTLE_S = 0.6
    LOOK_WAIT_S = 5.0
    MAX_TIME_S = 150.0

    def __init__(self, car, world, fence, target):
        self.car, self.world, self.fence, self.target = car, world, fence, target
        self.active, self.ok, self.status, self.log = False, None, "Not started", []

    def start(self, now):
        if self.active or not self.car.connected():
            return False
        x, y, heading = self.car.position()
        self.active, self.ok, self.status = True, None, "Going round an obstacle"
        left_of_it = turn_between(heading, heading_to((x, y), self.target)) >= -1.0
        self._sides = [1, -1] if left_of_it else [-1, 1]            # + = left
        self._blocked_heading, self._origin = heading, (x, y)
        self._steps, self._passed, self._started, self._swings, self._legs = 0, False, now, 0, []
        self._ready = now
        self._turn_to(self._along(), "side")
        return True

    def abort(self, reason):
        if not self.active:
            return
        self.active, self.ok, self.status = False, False, f"Stopped: {reason}"
        self.car.stop()

    def _along(self):
        return self._blocked_heading + (90.0 + self.SWING_DEG * self._swings) * self._sides[0]

    def _turn_to(self, heading, then):
        """Turn to the heading, then go on with `then` once the car has stood still."""
        delta = turn_between(self.car.position()[2], heading)
        self._moving, self._then = abs(delta) > 2.0, then
        if self._moving and not self.car.start_turn(delta):
            self.abort("could not start the turn")

    def _drive(self, cm, then):
        self._moving, self._then = True, then
        if not self.car.start_drive(cm, 50, 3):
            self.abort("could not start the drive")

    def _fail_side(self, why):
        side = "left" if self._sides[0] > 0 else "right"
        self.log.append(f"  round  : no way to the {side}: {why}")
        if self._legs:                    # back to where this began, step by step as it came, then try the other side
            return self._turn_to(self._legs[-1], "back")
        self._other_side()

    def _other_side(self):
        self._sides.pop(0)
        if not self._sides:
            self.active, self.ok, self.status = False, False, "Stopped: no way round the obstacle"
            return
        self._steps, self._passed, self._swings = 0, False, 0
        self._turn_to(self._along(), "side")

    def tick(self, now):
        if not self.active:
            return
        if not self.car.connected():
            return self.abort("the car disconnected")
        if now - self._started > self.MAX_TIME_S:
            return self.abort("going round took too long")
        if self._moving:
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self.abort("the car could not finish the move")
            self._moving, self._ready = False, now
        if now < self._ready + self.SETTLE_S:
            return
        step = self._then
        if step == "back":
            self._legs.pop()
            return self._drive(-self.STEP_CM, "returned")
        if step == "returned":
            return self._turn_to(self._legs[-1], "back") if self._legs else self._other_side()
        if step == "stepped":
            self._steps += 1
            self._legs.append(self.car.position()[2])
            return self._turn_to(heading_to(self.car.position()[:2], self.target), "look")
        reading = self.world.reading()
        if reading is None or reading.stamp < self._ready + 0.3:
            if now - self._ready > self.LOOK_WAIT_S:
                self.abort("no distance readings")
            return
        if step == "side":
            fence = self.fence()
            pose = self.car.position()
            if reading.cm is not None and reading.cm < self.SEEN_ALONG_CM and self._swings < self.MOST_SWINGS:
                self._swings += 1                            # this way leads toward it: swing away and look again
                return self._turn_to(self._along(), "side")
            if reading.cm is not None and reading.cm < self.STEP_CM + self.SIDE_ROOM_CM:
                return self._fail_side(f"something {reading.cm:.0f} cm along it")
            if fence is not None and abs(fence.allowed_drive(pose, self.STEP_CM)) < self.STEP_CM - 0.5:
                return self._fail_side("the edge of where the car may drive")
            self.log.append(f"  round  : step {self._steps + 1} along the obstacle")
            return self._drive(self.STEP_CM, "stepped")
        # looking toward the target
        away = math.dist(self.car.position()[:2], self.target)
        clear = reading.cm is None or reading.cm > self.CLEAR_CM or reading.cm >= away - SENSOR_AHEAD_CM
        if clear and self._passed:
            self.active, self.ok, self.status = False, True, "Past the obstacle"
            return
        self._passed = clear
        if not clear and self._steps >= self.MAX_STEPS:
            return self._fail_side(f"still blocked after {self._steps} steps")
        self._turn_to(self._along(), "side")
