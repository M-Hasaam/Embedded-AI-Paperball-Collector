"""Collect's car and pick-up move, held inside the fence (out of the goal area, in the work area): they stand in for the real ones
and cut short, or refuse, what would take the car's body over it. No screen or Bluetooth code.

fence() returns a fence.Fence while there is something to keep to, else None. on_block() is told when something was refused.
"""
import math

from helpers.goal_area import forward

LEAST_DRIVE_CM = 3.0          # the car cannot drive less than this usefully: with less room, the drive is refused
OVERSHOOT_CM = 1.5            # a drive can run this much past where it was to stop: that much room is left beyond every drive
OVERSHOOT_FAST_CM = 11.0      # ... and a drive at 100% this much (seen on the car)
LEAST_FAST_CM = 10.0          # with less room than this for a fast drive, it is made at 50%
SLOW_PCT = 50


class GoalGuardCar:
    """car: position() and everything else Collect asks of it."""

    def __init__(self, car, fence, on_block):
        self.car, self.fence, self.on_block = car, fence, on_block
        self.why = ""                # why the last drive was not started, for the log

    def __getattr__(self, name):
        return getattr(self.car, name)

    def start_drive(self, cm, speed, assist):
        self.why = ""
        fence = self.fence()
        if fence is not None:
            if speed > SLOW_PCT:
                room = self._room(fence, cm, OVERSHOOT_FAST_CM)
                if room >= min(abs(cm), LEAST_FAST_CM) - 1e-9:
                    return self.car.start_drive(self._cut(cm, room), speed, assist)
                speed = SLOW_PCT
            room = self._room(fence, cm, OVERSHOOT_CM)
            if room < min(abs(cm), LEAST_DRIVE_CM) - 1e-9:
                self.why = f"only {max(room, 0.0):.1f} cm of room before {fence.limited_by(self.car.position(), cm)}"
                self.on_block()
                return False
            cm = self._cut(cm, room)
        started = self.car.start_drive(cm, speed, assist)
        if not started:
            self.why = "the car did not take the command (not connected, or a path is running)"
        return started

    def _room(self, fence, cm, past):
        """How far of this drive may be asked for, leaving `past` cm to run on beyond it."""
        reach = abs(cm) + past
        allowed = abs(fence.allowed_drive(self.car.position(), math.copysign(reach, cm)))
        return abs(cm) if allowed >= reach - 1e-9 else allowed - past

    @staticmethod
    def _cut(cm, room):
        return cm if room >= abs(cm) - 1e-9 else math.copysign(round(room, 1), cm)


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
        fence = self.fence()
        if fence is not None and self._reaches_over(fence, move):
            self._refused = "Stopped: the pick-up would reach into the goal area or out of the work area"
            self.on_block()
            return False
        return self.player.start(move, now, *args, **kwargs)

    def _reaches_over(self, fence, move, pose=None):
        """Does any drive of the move, taken from where the car then stands and faces (after the drives and turns before it), take it
        over the fence, with room left to run past it?"""
        x, y, heading = self.car.position() if pose is None else pose
        for step in move.get("steps", []):
            if step.get("type") == "turn":
                heading += step["deg"]
            elif step.get("type") == "drive":
                cm = step["cm"]
                reach = abs(cm) + OVERSHOOT_CM
                if abs(fence.allowed_drive((x, y, heading), math.copysign(reach, cm))) < reach - 1e-9:
                    return True
                fx, fy = forward(heading)
                x, y = x + fx * cm, y + fy * cm
        return False
