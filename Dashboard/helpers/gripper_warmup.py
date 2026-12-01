"""The gripper warm-up: close, wait, open, wait, over and over, a number of times or until it is stopped. It only decides things,
without any screen or Bluetooth code, so tests drive it by hand."""


class GripperWarmup:
    """gripper: angle() (where it was last sent), speed() (deg/s), move(angle), connected().
    One round is a close and an open; after the last round the jaws are closed once more, so they end closed."""

    def __init__(self, gripper, closed, opened):
        self.gripper, self.closed, self.opened = gripper, closed, opened
        self.active, self.status = False, ""
        self.wait, self.times, self.rounds = 1.0, 0, 0            # times 0 = until stopped
        self.target = None                                        # where the jaws are on their way to
        self._moves, self._next_at = 0, 0.0

    def start(self, now, wait, times):
        if self.active or not self.gripper.connected():
            return False
        self.active, self.wait, self.times, self.rounds, self._moves = True, wait, times, 0, 0
        self._move(now)
        return True

    def stop(self, reason="stopped"):
        if self.active:
            self.active, self.status = False, f"Warm-up {reason} after {self.rounds} rounds"

    def tick(self, now):
        if not self.active:
            return
        if not self.gripper.connected():
            return self.stop("stopped: the car disconnected")
        if now >= self._next_at - 1e-9:
            self._move(now)

    def _move(self, now):
        """Send the next move: even ones close, odd ones open."""
        closing = self._moves % 2 == 0
        self.rounds = self._moves // 2                            # a round is over when the jaws start closing again
        start, self.target = self.gripper.angle(), self.closed if closing else self.opened
        self.gripper.move(self.target)
        self._moves += 1
        if self.times and self._moves == 2 * self.times + 1:      # that was the last close
            self.active, self.status = False, f"Warm-up done: {self.times} rounds"
            return
        self.status = f"Warm-up: {'closing' if closing else 'opening'}, round {self.rounds + 1}"
        self._next_at = now + abs(self.target - start) / max(self.gripper.speed(), 1) + self.wait
