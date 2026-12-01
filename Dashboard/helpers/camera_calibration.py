"""Calibrating the camera's distances by the car itself. A ball stands first_cm in front of the camera lens; the car reverses from it
in steps and, standing still at each stop, records where the ball's box ends in the picture. How far the ball is then comes from
how far the wheel encoders say the car went, so only the first distance has to be measured. No screen or Bluetooth code, so tests
drive it by hand.

  looking   the car stands still: pictures of the ball are collected, and the median of their rows is a point
  moving    the car drives back to the next stop
"""
import math
import statistics

from helpers.ball_distance import CalibrationError, DistanceModel


class Calibration:
    """world: ball() (the steady ball, with .stamp and .bottom_y), frame_stamp(). car: start_drive(cm, speed, assist), position(),
    motion_active(), motion_ok(), failure(), stop(), connected(). save(model): keeps the result (None = not kept)."""

    STEPS_CM = (10.0,) * 6 + (20.0,) * 4 + (10.0,)      # back, between one stop and the next
    MAX_TRAVEL_CM = 150.0                               # the car goes this far at most
    SPEED_PCT, ASSIST = 50, 3                           # where the wheel encoders are accurate; straight by gyro and encoders
    SETTLE_S = 0.6                                      # the car stands still this long before a picture counts ...
    FRAME_AFTER_S = 0.3                                 # ... and it must be taken this long after the car stopped
    PICTURES = 5                                        # a point is the median row of this many pictures
    LOST_S = 3.0                                        # no steady ball for this long: it is too far to be seen
    NO_PICTURE_S = 10.0                                 # no new camera picture for this long: the camera has stopped
    MIN_POINTS = 3
    WORST_OK_CM = 5.0                                   # a worst point farther off than this: try again

    def __init__(self, world, car, first_cm, save=None):
        self.world, self.car, self.first_cm, self.save = world, car, float(first_cm), save
        self.active, self.ok, self.status, self.log = False, None, "Not started", []
        self.samples, self.model, self.worst_cm = [], None, None      # samples: [(distance cm, picture row)]
        self._state, self._still, self._rows, self._step, self._from = "looking", 0.0, {}, 0, (0.0, 0.0)

    def start(self, now):
        if self.active or not self.car.connected():
            return False
        self.active, self.ok, self.samples, self.model, self.worst_cm, self.log = True, None, [], None, None, []
        self._state, self._still, self._rows, self._step = "looking", now, {}, 0
        self._from = tuple(self.car.position()[:2])
        self.status = "Calibrating: looking at the ball"
        self.log.append(f"calibrating the camera: the ball is {self.first_cm:g} cm from the lens, the car reverses from it")
        return True

    def abort(self, reason):
        if self.active:
            self._fail(f"Stopped: {reason}")

    def _end(self, ok, status):
        self.active, self.ok, self.status = False, ok, status
        self.log.append(status)

    def _fail(self, status, stop=True):
        self._end(False, status)
        if stop:
            self.car.stop()

    # -- the loop --
    def tick(self, now):
        if not self.active:
            return
        if not self.car.connected():
            return self._fail("the car disconnected", stop=False)
        if self._state == "moving":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self._fail(f"the car could not drive back ({self.car.failure()})")
            self._state, self._still, self._rows = "looking", now, {}
            return
        frame = self.world.frame_stamp()
        if frame is None or now - max(self._still, frame) > self.NO_PICTURE_S:
            return self._fail("no new camera picture")
        if now < self._still + self.SETTLE_S:
            return
        ball = self.world.ball()
        if ball is not None and ball.stamp >= self._still + self.FRAME_AFTER_S:
            self._rows[ball.stamp] = ball.bottom_y
        if len(self._rows) >= self.PICTURES:
            return self._record()
        if now - self._still > self.SETTLE_S + self.LOST_S:
            self._lost()

    def _record(self):
        row = statistics.median(self._rows.values())
        travelled = math.dist(self._from, self.car.position()[:2])
        distance = self.first_cm + travelled
        self.samples.append((distance, row))
        self.log.append(f"point {len(self.samples)}: ball {distance:.0f} cm, picture row {row:.0f}")
        if self._step >= len(self.STEPS_CM) or travelled + self.STEPS_CM[self._step] > self.MAX_TRAVEL_CM + 0.5:
            return self._finish()
        step = self.STEPS_CM[self._step]
        self._step += 1
        self.log.append(f"driving back {step:g} cm")
        self.status = f"Calibrating: point {len(self.samples)}, the ball is {distance:.0f} cm away, driving back {step:g} cm"
        if not self.car.start_drive(-step, self.SPEED_PCT, self.ASSIST):
            return self._fail("the car would not start the drive back")
        self._state = "moving"

    def _lost(self):
        n = len(self.samples)
        if n == 0:
            return self._fail("the ball is not seen: is it in front of the camera, 20 cm from the lens, with Detect paper balls on?")
        if n < self.MIN_POINTS:
            return self._fail(f"the ball was lost after {n} points: it takes at least {self.MIN_POINTS}")
        self.log.append("the ball is too far to be seen: the points so far are used")
        self._finish()

    def _finish(self):
        try:
            model = DistanceModel.fit(self.samples)
        except CalibrationError as e:
            return self._fail(str(e), stop=False)
        if self.save is not None:
            try:
                self.save(model)
            except OSError as e:
                return self._fail(f"could not save the calibration: {e}", stop=False)
        self.model = model
        self.worst_cm = max((abs(e[2]) for e in model.errors()), default=0.0)
        text = f"Calibrated from {len(self.samples)} points: the worst point is off by {self.worst_cm:.1f} cm"
        if self.worst_cm > self.WORST_OK_CM:
            text += ". That is a lot: try again (is the ball still, and its first distance right?)"
        self._end(True, text)
