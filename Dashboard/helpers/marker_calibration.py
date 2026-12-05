"""Full calibration with a printed marker (tools/goal_markers) standing against a flat wall: the car reverses from it up to END_CM
and at each stop compares the camera, the front sensor and the two wheel counters. No screen or Bluetooth code.

The front sensor is the reference: it is believed while it moves as the wheels or the marker's size in the picture say. The size
stands in only where it has no echo or agrees with neither. The wheels on their own also stop the car going past END_CM. Then it drives back toward the wall once at 100% and once at 50%, timed by the sensor. It saves the camera's
distance curve, a correction for each wheel's count and the two speeds."""
import json
import statistics
from collections import namedtuple
from pathlib import Path

import cv2

from helpers.ball_distance import CalibrationError, DistanceModel

MARKER_CM, MARGIN_CM = 8.0, 0.8          # the black square, and the white edge below it that stands on the floor

# row: where the floor is under it; height: the black square, pixels; corners: its 4 corners in the picture, when found in one
Marker = namedtuple("Marker", "stamp row height corners", defaults=(None,))


def find_marker(rgb, stamp):
    """The biggest 4x4 marker in the picture, or None."""
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    outlines, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    if ids is None:
        return None
    best = None
    for outline in outlines:
        top_left, top_right, bottom_right, bottom_left = outline.reshape(4, 2)
        height = float((bottom_left[1] - top_left[1] + bottom_right[1] - top_right[1]) / 2.0)
        if height > 0 and (best is None or height > best.height):
            row = float((bottom_left[1] + bottom_right[1]) / 2.0) + height * MARGIN_CM / MARKER_CM
            best = Marker(stamp, row, height, outline.reshape(4, 2))
    return best


def draw_marker(rgb, marker):
    """A copy of the picture with the found marker outlined, and the floor line the calibration takes under it."""
    out = rgb.copy()
    corners = marker.corners.astype("int32")
    green, thick = (0, 255, 0), max(2, out.shape[1] // 250)
    cv2.polylines(out, [corners.reshape(-1, 1, 2)], True, green, thick)
    left, right, row = int(corners[:, 0].min()), int(corners[:, 0].max()), int(round(marker.row))
    cv2.line(out, (left, row), (right, row), green, 1)
    cv2.putText(out, f"marker detected ({marker.height:.0f} px)", (left, min(out.shape[0] - 6, row + 22)),
                cv2.FONT_HERSHEY_SIMPLEX, max(0.5, out.shape[1] / 1100.0), green, thick)
    return out


def load_wheels(path):
    """(left, right) corrections: real cm per counted cm. (1, 1) without a usable file."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        left, right = float(data["left"]), float(data["right"])
    except (OSError, ValueError, KeyError, TypeError):
        return 1.0, 1.0
    return (left, right) if 0.8 <= left <= 1.25 and 0.8 <= right <= 1.25 else (1.0, 1.0)


def save_wheels(path, factors):
    Path(path).write_text(json.dumps({"left": round(factors[0], 4), "right": round(factors[1], 4)}, indent=2) + "\n",
                          encoding="utf-8")


class MarkerCalibration:
    """world: marker() (Marker of the newest picture, or None), reading() (.cm, .stamp), wheels() (the raw (left, right) counts).
    car: start_drive(cm, speed, assist), motion_active(), motion_ok(), failure(), stop(), connected().
    save(model, factors, speeds): factors is (left, right), speeds {percent: cm/s}; None / absent where it could not be measured."""

    END_CM = 250.0
    NEAR_STEP_CM, FAR_STEP_CM, FAR_FROM_CM = 10.0, 20.0, 60.0
    SPEED_PCT, ASSIST = 50, 1                  # gyro only: the wheel counters are what is being measured
    SETTLE_S, FRAME_AFTER_S, PICTURES = 0.8, 0.3, 5
    LOST_S = 5.0
    MIN_POINTS, MAX_STOPS = 3, 30
    MAX_OFFSET_CM = 6.0                        # between the front sensor and the camera lens (the lens is about 4 cm ahead)
    FIT_TRAVEL_CM = 80.0                       # a wheel is corrected only from this much travel that can be believed ...
    STEP_OFF_CM, STEP_OFF_SHARE = 4.0, 0.25    # ... a step off by more than both of these is not
    SPEED_RUNS = ((100, 100.0), (50, 80.0))    # percent, longest run toward the wall (cm)
    SPEED_END_CM, SPEED_MIN_CM = 60.0, 40.0    # the runs end no nearer than this; a shorter one measures nothing
    SPEED_STOP_CM = 40.0                       # the sensor reading less during a run: stop at once

    def __init__(self, world, car, first_cm, save=None, end_cm=END_CM):
        self.world, self.car, self.first_cm, self.save = world, car, float(first_cm), save
        self.END_CM = float(end_cm)            # how far back from the marker this run goes
        self.active, self.ok, self.status, self.log = False, None, "Not started", []
        self.samples, self.model, self.factors, self.speeds = [], None, (None, None), {}

    def start(self, now):
        if self.active or not self.car.connected():
            return False
        self.active, self.ok, self.samples, self.model, self.log = True, None, [], None, []
        self._offset, self._sizes, self._wheel_points, self._start_wheels = None, [], [], None
        self._driven = 0.0                     # how far back the wheels say the car has come
        self.speeds, self._runs, self._track, self._pct = {}, [], [], None
        self._look(now)
        self.status = "Calibrating: looking at the marker"
        self.log.append(f"full calibration: the marker is {self.first_cm:g} cm from the lens, reversing to {self.END_CM:g} cm")
        return True

    def abort(self, reason):
        if self.active:
            self._fail(f"Stopped: {reason}")

    def _fail(self, status, stop=True):
        self.active, self.ok, self.status = False, False, status
        self.log.append(status)
        if stop:
            self.car.stop()

    def _look(self, now):
        self._state, self._still = "looking", now
        self._seen, self._echoes = {}, {}

    def tick(self, now):
        if not self.active:
            return
        if not self.car.connected():
            return self._fail("the car disconnected")
        if self._state == "running":
            return self._tick_running(now)
        if self._state == "moving":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self._fail(f"the drive back failed ({self.car.failure()})")
            return self._look(now)
        if now < self._still + self.SETTLE_S:
            return
        marker, reading = self.world.marker(), self.world.reading()
        if marker is not None and marker.stamp >= self._still + self.FRAME_AFTER_S:
            self._seen[marker.stamp] = marker
        if reading is not None and reading.cm is not None and reading.stamp >= self._still + self.FRAME_AFTER_S:
            self._echoes[reading.stamp] = reading.cm
        if len(self._seen) >= self.PICTURES:
            return self._record(now)
        if now > self._still + self.SETTLE_S + self.LOST_S:
            if len(self.samples) < self.MIN_POINTS:
                return self._fail("the marker is not seen: is it standing flat, straight ahead, and the whole of it in the picture?")
            self.log.append("the marker is too far to be seen: the points so far are used")
            self._plan_speed(self.samples[-1][0])

    def _record(self, now):
        row = statistics.median(m.row for m in self._seen.values())
        height = statistics.median(m.height for m in self._seen.values())
        echo = statistics.median(self._echoes.values()) if self._echoes else None
        wheels = self.world.wheels()
        if wheels is not None and self._start_wheels is not None:
            self._driven = min(abs(w - s) for w, s in zip(wheels, self._start_wheels))     # the smaller: one may over-count
        if not self.samples:
            if echo is None:
                return self._fail("no front sensor reading: the sensor must see the wall under the marker")
            self._offset, distance, source = self.first_cm - echo, self.first_cm, "typed"
            if abs(self._offset) > self.MAX_OFFSET_CM:
                return self._fail(f"the sensor reads {echo:.1f} cm but you typed {self.first_cm:g} cm: measure again")
            self._start_wheels = wheels
        else:
            by_size = statistics.median(self._sizes) / height
            by_echo = None if echo is None else echo + self._offset
            by_wheels = self.first_cm + self._driven
            if by_echo is not None and (abs(by_echo - by_size) <= max(5.0, 0.1 * by_size)
                                        or (self._driven and abs(by_echo - by_wheels) <= max(5.0, 0.08 * by_wheels))):
                distance, source = by_echo, "sensor"
            else:
                distance, source = by_size, "marker size"
            if distance < self.samples[-1][0] + 2.0:
                return self._fail("the marker did not get farther away: did the car move?")
        if source != "marker size":
            self._sizes.append(distance * height)
        counted = ""
        if wheels is not None and self._start_wheels is not None:
            left, right = (abs(w - s) for w, s in zip(wheels, self._start_wheels))
            counted = f", wheels L {left:.1f} R {right:.1f} cm"
            if source == "sensor":
                self._wheel_points.append((distance - self.first_cm, left, right))
        self.samples.append((distance, row))
        heard = "no echo" if echo is None else f"{echo:.1f} cm"
        self.log.append(f"point {len(self.samples)}: {distance:.0f} cm by {source} (sensor {heard}), row {row:.0f}, "
                        f"marker {height:.0f} px{counted}")
        reached = max(distance, self.first_cm + self._driven)
        if reached >= self.END_CM - 3.0 or len(self.samples) >= self.MAX_STOPS:
            return self._plan_speed(distance)
        step = min(self.NEAR_STEP_CM if distance < self.FAR_FROM_CM else self.FAR_STEP_CM, max(3.0, self.END_CM - reached))
        self.status = f"Calibrating: {distance:.0f} of {self.END_CM:g} cm"
        if not self.car.start_drive(-round(step, 1), self.SPEED_PCT, self.ASSIST):
            return self._fail("the car would not start the drive back")
        self._state = "moving"

    def _plan_speed(self, distance):
        """From where the car now is (at least `distance` from the wall): one run toward it at each speed."""
        room = distance - self.SPEED_END_CM
        runs = []
        for pct, longest in self.SPEED_RUNS:
            cm = min(longest, room * 0.55 if not runs else room)
            if cm >= self.SPEED_MIN_CM:
                runs.append((pct, round(cm)))
                room -= cm
        if len(runs) < len(self.SPEED_RUNS):
            self.log.append("speed: not far enough from the wall to measure every speed")
        self._runs = runs
        self._next_run()

    def _next_run(self):
        if not self._runs:
            return self._finish()
        self._pct, cm = self._runs.pop(0)
        self._track, self._state = [], "running"
        self.status = f"Calibrating: timing a {cm} cm run at {self._pct}%"
        if not self.car.start_drive(cm, self._pct, self.ASSIST):
            return self._fail("the car would not start the speed run")

    def _tick_running(self, now):
        reading = self.world.reading()
        if reading is not None and reading.cm is not None and (not self._track or reading.stamp > self._track[-1][0]):
            self._track.append((reading.stamp, reading.cm))
            if reading.cm < self.SPEED_STOP_CM:
                self.car.stop()
                self.log.append(f"speed: stopped, the wall is {reading.cm:.0f} cm ahead")
                self._runs = []
                return self._finish()
        if self.car.motion_active():
            return
        speed = self._speed_of(self._track)
        if speed is None:
            self.log.append(f"speed at {self._pct}%: too few sensor readings to measure it")
        else:
            self.speeds[self._pct] = speed
            self.log.append(f"speed at {self._pct}%: {speed:.1f} cm/s")
        self._next_run()

    @staticmethod
    def _speed_of(track):
        """cm/s from [(time, sensor cm)] of one run, leaving out the start and the stop: the slope of the middle 70%."""
        if len(track) < 4:
            return None
        first, last = track[0][1], track[-1][1]
        edge = (first - last) * 0.15
        middle = [(t, cm) for t, cm in track if last + edge <= cm <= first - edge]
        if len(middle) < 4 or middle[-1][0] - middle[0][0] < 0.4:
            return None
        mean_t = sum(t for t, _ in middle) / len(middle)
        mean_cm = sum(cm for _, cm in middle) / len(middle)
        slope = sum((t - mean_t) * (cm - mean_cm) for t, cm in middle) / sum((t - mean_t) ** 2 for t, _ in middle)
        return -slope if -slope > 1.0 else None

    def _wheel_factor(self, index, name):
        """cm driven per cm counted, from the steps between sensor points; a step where the count jumps or stops is left out."""
        points = [(0.0, 0.0)] + [(real, p[index]) for real, *p in self._wheel_points]
        steps = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:])]
        good = [(real, c) for real, c in steps
                if real > 0 and c > 0 and abs(c - real) <= max(self.STEP_OFF_CM, self.STEP_OFF_SHARE * real)]
        if len(good) < len(steps):
            self.log.append(f"{name} wheel: {len(steps) - len(good)} of {len(steps)} steps left out (the count did not "
                            "follow the distance)")
        if len(good) * 3 < len(steps) * 2:
            self.log.append(f"{name} wheel: its counts do not follow the distance: check this encoder")
            return None
        real, counted = sum(r for r, _ in good), sum(c for _, c in good)
        if len(good) < 2 or real < self.FIT_TRAVEL_CM:
            self.log.append(f"{name} wheel: not enough sensor points to correct it")
            return None
        factor = real / counted
        if not 0.8 <= factor <= 1.25:
            self.log.append(f"{name} wheel: {factor:.3f} is not believable: check this encoder")
            return None
        self.log.append(f"{name} wheel: {factor:.3f} cm driven per cm counted")
        return factor

    def _finish(self):
        try:
            model = DistanceModel.fit(self.samples)
        except CalibrationError as e:
            return self._fail(str(e), stop=False)
        self.factors = (self._wheel_factor(0, "left"), self._wheel_factor(1, "right"))
        self.log.append(f"front sensor: add {self._offset:+.1f} cm for the distance from the lens")
        if self.save is not None:
            try:
                self.save(model, self.factors, self.speeds)
            except OSError as e:
                return self._fail(f"could not save the calibration: {e}", stop=False)
        self.model = model
        worst = max((abs(e[2]) for e in model.errors()), default=0.0)
        wheels = sum(f is not None for f in self.factors)
        self.active, self.ok = False, True
        self.status = (f"Calibrated to {self.samples[-1][0]:.0f} cm from {len(self.samples)} points (camera off by up to "
                       f"{worst:.0f} cm), {wheels} of 2 wheels corrected"
                       + "".join(f", {pct}%: {cm_s:.0f} cm/s" for pct, cm_s in self.speeds.items()))
        self.log.append(self.status)
