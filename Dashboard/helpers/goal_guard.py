"""Collect's car and pick-up move, held inside the fence (out of the goal area, in the work area): they stand in for the real ones
and cut short, or refuse, what would take the car's body over it. No screen or Bluetooth code.

fence() returns a fence.Fence while there is something to keep to, else None. on_block() is told when something was refused.
"""
import math

from helpers.moves import forward_cm

LEAST_DRIVE_CM = 3.0          # the car cannot drive less than this usefully: with less room, the drive is refused
OVERSHOOT_CM = 1.5            # a drive can run this much past where it was to stop: that much room is left beyond every drive


class GoalGuardCar:
    """car: position() and everything else Collect asks of it."""

    def __init__(self, car, fence, on_block):
        self.car, self.fence, self.on_block = car, fence, on_block

    def __getattr__(self, name):
        return getattr(self.car, name)

    def start_drive(self, cm, speed, assist):
        fence = self.fence()
        if fence is not None:
            reach = abs(cm) + OVERSHOOT_CM
            allowed = abs(fence.allowed_drive(self.car.position(), math.copysign(reach, cm)))
            if allowed < reach - 1e-9:
                room = allowed - OVERSHOOT_CM
                if room < LEAST_DRIVE_CM:
                    self.on_block()
                    return False
                cm = math.copysign(round(room, 1), cm)
        return self.car.start_drive(cm, speed, assist)


class GoalGuardPlayer:
    """player: a moves.MovePlayer. A move that would drive the car over the fence is not started: it is then not active, not ok, and
    its status says why."""

    def __init__(self, player, car, fence, on_block):
        self.player, self.car, self.fence, self.on_block = player, car, fence, on_block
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
        fence, forward = self.fence(), forward_cm(move)
        reach = forward + OVERSHOOT_CM
        if fence is not None and forward > 0 and fence.allowed_drive(self.car.position(), reach) < reach - 1e-9:
            self._refused = "Stopped: the pick-up would reach into the goal area or out of the work area"
            self.on_block()
            return False
        return self.player.start(move, now, *args, **kwargs)
