"""The simulation's time. It runs at a chosen multiple of real time, handed out in the same small steps at every speed, so that
what the dashboard does at 8x is what it does at 1x, only sooner. dashboard.py installs it as time.monotonic when it runs as the
simulation; the real dashboard keeps real time."""

STEP_S = 0.03                  # one step, about one turn of the screen's loop
MOST_REAL_S = 0.1              # after a stall (a dragged window, a busy laptop) no more real time than this is made up for


class SimClock:
    STEP_S, MOST_REAL_S = STEP_S, MOST_REAL_S

    def __init__(self, real):
        """real: the true clock, a function that returns seconds."""
        self.real = real
        self.speed = 1
        self.time = self._seen = real()
        self._owed = 0.0       # simulated time that is due and not yet a whole step

    def monotonic(self):
        return self.time

    def steps(self):
        """The steps that are due: the clock moves on by one before each is handed out."""
        now = self.real()
        passed, self._seen = min(max(now - self._seen, 0.0), self.MOST_REAL_S), now
        self._owed += passed * self.speed
        while self._owed >= self.STEP_S - 1e-9:
            self._owed -= self.STEP_S
            self.time += self.STEP_S
            yield
