"""The car as Collect travels with it: a drive to a place that an obstacle stops is taken up again after stepping round. No screen
or Bluetooth code."""
from helpers import obstacles
from helpers.sidestep import Sidestep

NO_WAY = "no way round the obstacle"


class RoundingCar:
    """Everything of `car`, and start_return() that gets round obstacles; the caller ticks it. world: reading(), ball_ahead()
    (is a ball what stands straight ahead?). fence(): a fence.Fence or None. marks: the map's red lines."""

    MAX_AROUND = 4                 # times round on one drive before the place counts as blocked

    def __init__(self, car, world, fence, marks, replan=None):
        self.car, self.world, self.fence, self.marks, self.replan = car, world, fence, marks, replan
        self.blocked = False
        self.log = []
        self._travel, self._state, self._good, self._why = False, "", True, ""
        self._to, self._rounds, self._step = None, 0, None

    def __getattr__(self, name):
        return getattr(self.car, name)

    @property
    def travelling(self):
        return self._travel and self._state != ""

    def start_return(self, x, y, heading, *stage):
        self._travel, self._to, self._rounds, self.blocked = True, (x, y, heading, *stage), 0, False
        self._good, self._why = True, ""
        if self.replan is None and obstacles.blocks(self.marks, self.car.position()[:2], (x, y), self._dims()):
            self._state = "blocked"                       # a red line is known to be in the way: step round it first
            return True
        return self._drive_on()

    def _dims(self):
        fence = self.fence()
        if fence is not None:
            return fence.dims
        from helpers.car_dims import CarDims
        return CarDims()

    def _drive_on(self):
        if not self.car.start_return(*self._to):
            self._end(False, self.car.failure() or "could not start the drive")
            return False
        self._state = "driving"
        return True

    def _end(self, good, why=""):
        self._state, self._good, self._why = "", good, why

    def tick(self, now):
        if not self.travelling:
            return
        if self._state == "driving":
            if self.car.motion_active():
                return
            if self.car.motion_ok():
                return self._end(True)
            why = self.car.failure()
            if "obstacle" not in why:
                return self._end(False, why)
            if self.world.ball_ahead() and self.marks:
                self.marks.pop()                          # a ball stopped it: nothing to draw a red line for
            self._state = "blocked"
        if self._state == "blocked":
            if self._rounds >= self.MAX_AROUND:
                self.blocked = True
                return self._end(False, NO_WAY)
            self._rounds += 1
            if self.replan is not None:
                self.replan()
                self.log.append("  astar  : obstacle ahead, adopting alternative A* path to goal")
                if not self._drive_on():
                    self.blocked = True
                    return self._end(False, NO_WAY)
                return
            self._step = Sidestep(self.car, self.world, self.fence, self._to[:2])
            if not self._step.start(now):
                return self._end(False, "could not start going round")
            self._state = "stepping"
            return
        step = self._step
        step.tick(now)
        self.log.extend(step.log)
        step.log.clear()
        if self._step is not step or step.active:           # stopped while it ticked, or still going
            return
        if step.ok:
            self._drive_on()
        else:
            self.blocked = True
            self._end(False, NO_WAY)

    # -- as a car --
    def start_drive(self, cm, speed, assist):
        self._travel = False
        return self.car.start_drive(cm, speed, assist)

    def start_turn(self, deg):
        self._travel = False
        return self.car.start_turn(deg)

    def motion_active(self):
        return self.travelling if self._travel else self.car.motion_active()

    def motion_ok(self):
        return self._good if self._travel else self.car.motion_ok()

    def failure(self):
        return self._why if self._travel else self.car.failure()

    def stop(self):
        step, self._step = self._step, None
        if self.travelling:
            self._end(False, "stopped")
        if step is not None and step.active:
            step.abort("stopped")                         # (stops the car)
        else:
            self.car.stop()
