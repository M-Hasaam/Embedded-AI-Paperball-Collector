"""Wheel counts that change while nothing is driving the car are noise (a floating or disturbed encoder wire), not movement: they are
left out of what the dashboard goes by. This cannot reach the car's own counting, which runs its drives."""

COAST_S = 1.5            # after the last sign of driving, counts still count this long: the car rolls on, readings arrive late
TURN_COAST_S = 0.3       # ... but after a turn or a pause between drives only this long: the car does not roll on (a left counter ran 97 cm
                         # backwards in the 1.5 s after a turn, with the car standing)


class IdleWheels:
    def __init__(self):
        self.reset()

    def reset(self):
        """The car's counters start again (reset, or a new connection)."""
        self._last = None
        self._ignored = [0.0, 0.0]
        self._driven_at = self._rolled_at = float("-inf")

    def driving(self, now, rolls=True):
        """The car has just been told to move, or says it is moving. rolls=False: only something that stops dead (a turn on the
        spot, a path that is between two drives)."""
        self._driven_at = now
        if rolls:
            self._rolled_at = now

    def feed(self, left, right, now, count_all=False):
        """The car's (left, right) counts -> (left, right, ignored): what to go by, and whether this change was thrown away.
        count_all: the bypass, for turning the wheels by hand when testing."""
        ignored = False
        if self._last is not None and not count_all and now - self._rolled_at > COAST_S                 and now - self._driven_at > TURN_COAST_S:
            change = (left - self._last[0], right - self._last[1])
            ignored = any(abs(c) > 1e-6 for c in change)
            self._ignored = [total + c for total, c in zip(self._ignored, change)]
        self._last = (left, right)
        return left - self._ignored[0], right - self._ignored[1], ignored
