"""Collect's car and pick-up move, held out of the goal area: they stand in for the real ones and cut short, or refuse, what would
take the car's body into the circle. No screen or Bluetooth code.

area() returns (goal, dims) while a goal area is placed, else None. on_block() is told when something was refused.
"""
import math

from helpers.goal_area import allowed_drive
from helpers.moves import forward_cm

LEAST_DRIVE_CM = 3.0          # the car cannot drive less than this usefully: with less room, the drive is refused
OVERSHOOT_CM = 1.5            # a drive can run this much past where it was to stop: that much room is left beyond every drive


class GoalGuardCar:
    """car: position() and everything else Collect asks of it."""

    def __init__(self, car, area, on_block):
        self.car, self.area, self.on_block = car, area, on_block

    def __getattr__(self, name):
        return getattr(self.car, name)

    def start_drive(self, cm, speed, assist):
        area = self.area()
        if area is not None:
            reach = abs(cm) + OVERSHOOT_CM
            allowed = abs(allowed_drive(self.car.position(), math.copysign(reach, cm), *area))
            if allowed < reach - 1e-9:
                room = allowed - OVERSHOOT_CM
                if room < LEAST_DRIVE_CM:
                    self.on_block()
                    return False
                cm = math.copysign(round(room, 1), cm)
        return self.car.start_drive(cm, speed, assist)


class GoalGuardPlayer:
    """player: a moves.MovePlayer. A move that would drive the car into the area is not started: it is then not active, not ok, and
    its status says why."""

    def __init__(self, player, car, area, on_block):
        self.player, self.car, self.area, self.on_block = player, car, area, on_block
        self._refused = ""

    def __getattr__(self, name):
        return getattr(self.player, name)

    @property
    def active(self):
        return self.player.active

    @property
    def ok(self):
        return False if self._refused else self.player.ok

    @property
    def status(self):
        return self._refused or self.player.status

    def start(self, move, now, *args, **kwargs):
        self._refused = ""
        area, forward = self.area(), forward_cm(move)
        reach = forward + OVERSHOOT_CM
        if area is not None and forward > 0 and allowed_drive(self.car.position(), reach, *area) < reach - 1e-9:
            self._refused = "Stopped: the pick-up would reach into the goal area"
            self.on_block()
            return False
        return self.player.start(move, now, *args, **kwargs)
