"""Collect: driving the car to a paper ball and picking it up. This file holds the pieces that decide things, without any screen or
Bluetooth: the tracker that finds a steady ball in the detector's results (here), and the Approach state machine (below)."""
import math
from collections import deque
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Ball:
    x_ratio: float          # the box centre across the picture: 0 = left edge, 1 = right edge
    bottom_y: float         # the bottom edge of the box in picture pixels (how far down the picture the ball touches the floor)
    stamp: float            # time.monotonic() when the detector finished this picture
    # the rest is only for the log
    width: float = field(default=0.0, compare=False)              # the box, in picture pixels
    height: float = field(default=0.0, compare=False)
    confidence: float = field(default=0.0, compare=False)         # how sure the model is, 0 to 1
    in_view: int = field(default=1, compare=False)                # balls on the floor in this picture
    bottom_ratio: float = field(default=None, compare=False)      # the bottom edge down the picture: 0 = top, 1 = bottom


class BallTracker:
    """Picks the nearest ball (the lowest in the picture) from each detector result and calls it steady after `need_frames`
    results in a row whose ball moved no more than `max_jump_px` pixels. One stray box does not make the car turn. Of balls
    about equally near, it takes the one closest to the grab line (`aim`, across the picture): the car then stays with the ball
    it has turned to, instead of turning from one to another whose bottom edge looks lower from there."""

    SAME_NEAR = 0.20             # balls whose distances differ by no more than this share of it are about equally near
    HORIZON_FRAC = 0.25          # the floor's far edge, down the picture: how far below it a ball stands says how near it is
    HELD_ABOVE_FRAC = 0.23       # a box whose bottom edge is in the top 23% of the picture is the ball in the gripper, not on the floor
    #                              (the floor's far edge is at ~25%, so a ball 2 m away, bottom edge ~34%, is still a floor ball)

    def __init__(self, need_frames=3, max_jump_px=15.0, max_gap=2, hold_s=1.0):
        # max_gap results in a row without a ball are put up with (a hard ball flickers around the confidence threshold), and so is
        # any gap shorter than hold_s seconds (a moving car blurs the ball for a few results)
        self.need_frames, self.max_jump_px, self.max_gap, self.hold_s = need_frames, max_jump_px, max_gap, hold_s
        self.aim = 0.5               # where across the picture a ball is wanted (the grab spot's place); kept over reset()
        self.reset()

    def reset(self):
        self._seen = deque(maxlen=100)    # (time, place across) of every result that showed a ball on the floor
        self._last_id = None
        self._ball = None
        self._centre = None          # the previous result's centre (x, y) in pixels
        self._count = 0
        self._gap = 0                # results in a row without a ball
        self._size = 0.0             # the ball's box, longest side, in pixels
        self._last_seen = None       # time of the last result that showed a ball

    def update(self, result):
        if result.frame_id == self._last_id:
            return
        self._last_id = result.frame_id
        floor = [det for det in result.detections if det.y2 >= self.HELD_ABOVE_FRAC * result.height]
        if not floor:
            self._gap += 1
            if self._gap > self.max_gap and (self._last_seen is None or result.stamp - self._last_seen > self.hold_s):
                self._ball, self._centre, self._count = None, None, 0
            return                   # a short gap: the ball is still there, and keeps the time of the picture it was last seen in
        self._gap = 0
        self._last_seen = result.stamp
        closeness = [self._closeness(det, result) for det in floor]
        near = [det for det, c in zip(floor, closeness) if c >= (1.0 - self.SAME_NEAR) * max(closeness)]
        d = min(near, key=lambda det: abs((det.x1 + det.x2) / 2.0 / result.width - self.aim))
        centre = ((d.x1 + d.x2) / 2.0, (d.y1 + d.y2) / 2.0)
        size = float(max(d.x2 - d.x1, d.y2 - d.y1))
        # a close ball is boxed whole in one result and by its top half in the next: its centre moves about as far as its own size
        allowed = max(self.max_jump_px, 0.75 * max(size, self._size))
        if self._centre is not None and max(abs(centre[0] - self._centre[0]), abs(centre[1] - self._centre[1])) <= allowed:
            self._count += 1
        else:
            self._count = 1
        self._centre, self._size = centre, size
        self._seen.append((result.stamp, centre[0] / result.width))
        self._ball = Ball(centre[0] / result.width, float(d.y2), result.stamp, width=float(d.x2 - d.x1), height=float(d.y2 - d.y1),
                          confidence=float(d.score), in_view=len(floor), bottom_ratio=d.y2 / result.height)

    def _closeness(self, det, result):
        """Bigger = nearer, in proportion to 1 / distance. How far a ball stands below the horizon says how far it is *ahead*;
        one off to the side is farther away than that, by the angle it is seen at (a turn changes the angle, not the distance)."""
        below = max(det.y2 / result.height - self.HORIZON_FRAC, 0.001)
        across = (det.x1 + det.x2) / 2.0 / result.width
        return below * math.cos(math.radians(ball_angle_deg(across)))

    def ball(self):
        """The newest steady ball, else None."""
        return self._ball if self._count >= self.need_frames else None

    def seen_since(self, stamp):
        """How many results since `stamp` showed a ball on the floor (steady or not, so a ball that is still rolling counts)."""
        return sum(1 for t, _ in self._seen if t >= stamp)

    def spread_since(self, stamp):
        """(leftmost, rightmost, results) of the ball's place across the picture since `stamp`; None if none showed it."""
        places = [x for t, x in self._seen if t >= stamp]
        return (min(places), max(places), len(places)) if places else None


# ---- the approach -------------------------------------------------------------------------------------------------------------

from typing import NamedTuple, Optional, Protocol          # noqa: E402

from helpers.ball_distance import ball_angle_deg, turn_to_ball   # noqa: E402
from helpers.moves import front_text                          # noqa: E402
from helpers.calibration import load_motion, load_approach              # noqa: E402
from helpers.path_settings import BRAKE_CM, ROLL_AHEAD_CM, ROLL_LAG_CM, ROLL_MIN_CM      # noqa: E402

NUMBERS = load_approach()              # the measured numbers of the approach, from calibration/approach.json


class Reading(NamedTuple):
    cm: Optional[float]      # the ultrasonic distance; None = no echo (nothing in front, or too far)
    stamp: float             # time.monotonic() when it arrived


class Telemetry(NamedTuple):
    heading: Optional[float] = None      # the gyro's heading in degrees, + = left, not wrapped at 360
    left_cm: Optional[float] = None      # how far each wheel's encoder has counted
    right_cm: Optional[float] = None
    gripper: str = "no readings"         # the sensor in the gripper, in words: "38 mm", "out of range", "no readings"


class World(Protocol):
    def ball(self) -> Optional[Ball]: ...                    # the steady ball, if there is one
    def frame_stamp(self) -> Optional[float]: ...            # time of the newest camera result
    def reading(self) -> Optional[Reading]: ...              # the newest ultrasonic reading
    def camera_cm(self, ball: Ball) -> Optional[float]: ...  # distance by the camera model; None when not calibrated
    def balls_seen_since(self, stamp: float) -> int: ...     # camera results since then that showed a ball on the floor
    def ball_spread(self, since: float) -> Optional[tuple]: ...   # (leftmost, rightmost, results), for the log
    def telemetry(self) -> Telemetry: ...                    # gyro, wheels and gripper sensor, for the log
    def gripper_holds(self, since: float) -> Optional[bool]: ...    # is a ball in the jaws, by a reading taken since then; None = no


@dataclass
class Rolling:
    """A drive that is watched while it runs: a fast one, or the slow one it was changed into without stopping."""
    since: float                    # when it was sent: only a reading taken after that says anything about it
    start: tuple                    # where the car was then
    cm: float                       # how far it was asked
    fast: bool
    ball_cm: float = 0.0            # fast: how far off the ball was thought to be ...
    sure: bool = True               # ... by the sensor or the camera, not only the least that its size allows
    done_cm: float = 0.0            # how far the car had come before it
    corrections: int = 0            # slow: how often the sensor has changed its length (2 = its length is the sensor's)


class Approach:
    """Drives the car to the paper ball and plays the pick-up move. The camera gives the left-right direction; the ultrasonic sensor
    (read while the car stands still, on fresh data only) says when the ball is in the pick range; the camera distance cross-checks it.
    Anything unexpected stops the car (abort) instead of guessing."""

    TURN_TOL_DEG = 1.5              # car degrees: no turn when the ball needs less than this
    TURN_SHORT_DEG = NUMBERS["turn_short_deg"]            # the car stops this much short of a turn (median of 106 logged turns): ask for this much more
    SENSOR_SEES_DEG = 10.0          # the sensor's reading is the ball's distance only with the ball this close to straight ahead
    ASSUMED_CM = 40.0               # distance used for a turn when neither the sensor nor the camera can say
    SETTLE_S = load_motion()["camera_settle_s"]
    FRAME_AFTER_S = 0.3
    READING_AFTER_S = 0.35
    BRAKE_ROLL_S = 0.6              # after stopping a fast drive: the car rolls on this long before it stands still
    CORRECT_CM = 3.0                # the sensor shortens a slow part that was planned without it, when off by more than this
    MIN_EXTEND_CM = 2.0             # a drive goes on at 100% while the ball looks at least this much beyond the braking distance
    FAST_CM_S = 30.0                # how fast the car goes at 100%: a picture is this much out of date for each second of its age
    NO_BALL_S = 3.0                 # standing still this long without seeing the ball = lost
    FRAME_STALE_S = 1.5             # no new picture for this long: the camera is pausing, so wait and judge nothing
    CAMERA_WAIT_S = 10.0            # the Wi-Fi camera pauses now and then; with the car standing still, wait this long for it
    VERIFY_LOOK_S = 0.8             # the pick is judged only after watching this long without a pause
    READING_STALE_S = 2.0
    READING_WAIT_S = 15.0           # the car's data drops out for ~10 s now and then: standing still, wait this long for it before giving up
    MAX_DECISIONS = 25
    MAX_TIME_S = 90.0
    FAR_CM = 60.0                   # up to here the sensor's reading is taken as the ball's distance
    HOP_MIN_CM = 3.0
    HOP_MAX_CM = 25.0               # the longest drive back
    FAST_MAX_CM = 100.0             # the longest drive at 100%: then the car looks and aims again
    MIN_FAST_CM = 10.0              # a fast drive shorter than this is not worth it: it overshoots
    BLIND_HOP_CM = 10.0             # beyond the sensor: the shortest hop, and the one used when nothing says how far the ball is
    SIZE_CM_PX = NUMBERS["size_cm_px"]             # a ball's box this many pixels wide would be 1 cm away: distance >= this / width. The logged ball
    #                                 gives about 4000, so a smaller ball (down to three quarters of it) is still not driven past
    BLIND_WAIT_S = 1.5              # something closer than the pick range and no ball in view for this long: too close to see it
    RECOVER_BACK_CM = 12.0          # lost after driving forward: back up this far and look again
    TOO_CLOSE_EXTRA_CM = 6.0        # too close: back up to the pick distance and this much more
    MAX_RECOVERS = 3                # back-ups per attempt before giving up
    AGREE_CM = 8.0
    AGREE_FRACTION = 0.25
    CAMERA_MARGIN_CM = NUMBERS["camera_margin_cm"]
    VERIFY_S = 1.5                  # after the move the car stands still this long, and the camera looks for a ball left on the floor
    MISS_FRAMES = 2                 # this many results showing a floor ball (after the move) means the pick missed
    GRIP_LOOK_S = 0.8               # the gripper sensor judges the pick this long after the move (the camera only without it)
    MAX_ATTEMPTS = 5
    SEARCH_STEP_DEG = 30.0          # no ball in view: turn this far and look again. The camera sees 55 degrees, but sits ahead of
    #                                 the point the car turns about: with wider steps a ball nearer than ~65 cm can fall between two
    IN_THE_WAY_CM = 20.0            # after backing up to look: this much beyond the pick range and still no ball = an obstacle
    SEARCH_TURNS = 12               # ... this many times, once all the way round, then there is none
    RETRY_BACK_CM = 10.0            # after a miss: back up this far, then turn to the ball's new place and approach again

    _reading_wait_logged = False

    def __init__(self, world, car, player, move, spot):
        self.world, self.car, self.player, self.move, self.spot = world, car, player, move, spot
        self.active, self.ok, self.status, self.log = False, None, "Not started", []
        self._state = "deciding"                    # deciding / moving / picking / verifying
        self._started = 0.0                         # when this attempt began (the time limit is per attempt)
        self._verify_since = 0.0
        self.attempts = 0
        self.search_turns = self.SEARCH_TURNS       # a look for a ball turns this many times at most (fewer where a ball is expected)
        self.leave_search = None                     # callable: True once a ball is known elsewhere, so there is no need to turn on
        self._ready_since = float("-inf")           # when the last motion ended and the car stood still
        self.no_ball_s = self.NO_BALL_S
        self._last_ball_seen = 0.0
        self._decisions = 0
        self._recoveries = 0                        # back-ups to find the ball again, in this attempt
        self._searched = 0                          # turns made looking for a ball since the car last drove at one
        self._drove_forward = False                 # a forward hop was made in this attempt: the ball may now be too close to see
        self._now, self._pressed = 0.0, 0.0         # the latest tick, and when Collect was pressed (for the log)
        self._motion = None                         # (kind, value, telemetry before) of a motion whose result is not logged yet
        self._rolling = None                        # the running drive, while it is watched
        self._plan = (0.0, True)                    # of the fast drive just decided on: ball_cm, sure (see Rolling)
        self._last_ball = None                      # the last steady ball seen, for the log
        self._paused_since = None                   # the camera has been silent since then (the car is standing still)
        self._eyes_since = float("-inf")            # the camera came back from a pause then: "no ball" counts only from here
        self._look_from = None                      # the first picture of an unbroken look at the floor after the pick

    # -- control --
    def start(self, now):
        if self.active or not self.car.connected():
            return False
        self.active, self.ok, self.status, self.log = True, None, "Looking for the ball", []
        self._state, self._started, self._ready_since = "deciding", now, float("-inf")
        self._last_ball_seen, self._decisions, self.attempts = now, 0, 1
        self._recoveries, self._drove_forward, self._searched = 0, False, 0
        self._now, self._pressed, self._motion, self._last_ball = now, now, None, None
        self._paused_since, self._eyes_since, self._look_from = None, float("-inf"), None
        self._rolling = None
        return True

    def abort(self, reason, show=True):
        """Stop everything. `show`: first write down where things stood (not needed right after a decision, which just did)."""
        if not self.active:
            return
        if show:
            self._log_result()
            self._log_scene(self._now, self.world.ball(), self.world.reading())
        self.active, self.ok, self.status = False, False, f"Stopped: {reason}"
        self.car.stop()
        if self.player.active:
            self.player.abort(reason)

    def _finish_ok(self):
        self.active, self.ok, self.status = False, True, "Done: picked"

    # -- the loop --
    def tick(self, now):
        if not self.active:
            return
        self._now = now
        self._last_ball = self.world.ball() or self._last_ball
        if not self.car.connected():
            return self.abort("the car disconnected")
        if now - self._started > self.MAX_TIME_S:
            return self.abort("took too long")
        if self._state == "picking":
            return self._tick_picking(now)
        if self._state == "verifying":
            return self._tick_verifying(now)
        if self._state == "moving":
            if self.car.motion_active():
                return self._watch_drive(now)
            if not self.car.motion_ok():
                return self.abort("the car could not finish the move")
            self._ready_since, self._state = now, "deciding"
        if now < self._ready_since + self.SETTLE_S:
            return
        self._tick_deciding(now)

    # -- a drive that is watched while it runs --
    def _watch_drive(self, now):
        """A drive at 100% is changed into a slow one without stopping, shortly before it ends or as soon as a reading taken
        during it is down to the braking distance. The slow one is corrected by such a reading too."""
        drive = self._rolling
        if drive is None:
            return
        reading = self.world.reading()
        near = None                                          # a reading taken during this drive that can be the ball's distance
        if reading is not None and reading.cm is not None and reading.stamp > drive.since and reading.cm <= self.FAR_CM:
            near = reading.cm
        gone = math.dist(drive.start, self.car.position()[:2])
        if drive.fast:
            self._slow_down(now, drive, gone, near)
        elif near is not None and drive.corrections < 2:
            self._correct(now, drive, gone, near)

    def _slow_down(self, now, drive, gone, near):
        pick = self.spot.ultrasonic_cm
        due = gone >= drive.cm - min(ROLL_AHEAD_CM, drive.cm / 2)       # the place where the next drive is sent
        expected = drive.ball_cm - gone
        tol = max(self.AGREE_CM, self.AGREE_FRACTION * expected)
        odd = near is not None and drive.sure and abs(near - expected) > tol    # the camera and the sensor are not about one ball
        if odd and near <= BRAKE_CM and near < expected:
            return self._brake(now, f"the sensor reads {near:.1f} cm, much nearer than the ball")
        if near is not None and not odd and (near <= BRAKE_CM or due):
            est, sure = near, True                           # the sensor has the ball
        elif due:
            seen = self._ball_now(now, drive)                # where the ball looks to be now, by a picture taken during the drive
            est, sure = seen if seen is not None else (expected, drive.sure)
        else:
            return
        if est - BRAKE_CM >= self.MIN_EXTEND_CM:
            return self._extend(now, drive, gone, est, sure)
        left = round(est - pick - ROLL_LAG_CM, 1)
        if left < ROLL_MIN_CM:
            return self._brake(now, "too little left to slow down in")
        self._roll_on(now, drive.done_cm + gone, left, est, sure, 2 if est == near else 0)

    def _ball_now(self, now, drive):
        """(how far the ball is as the car is to aim at it, whether the sensor or camera says so and not only its size) by the newest
        picture of the ball taken since the drive began, brought up to date for how far the car has driven since; None without one."""
        ball = self.world.ball()
        if ball is None or ball.stamp <= drive.since:
            return None
        passed = self.FAST_CM_S * max(now - ball.stamp, 0.0)
        c = self.world.camera_cm(ball)
        if c is not None:
            return c - self.CAMERA_MARGIN_CM - passed, True
        size = max(ball.width, ball.height)
        return (self.SIZE_CM_PX / size - passed, False) if size else None

    def _extend(self, now, drive, gone, ball_cm, sure):
        """The ball still looks farther than the braking distance: the car goes on at 100% with another drive, planned like the first,
        instead of slowing down to a ball that is not there yet."""
        leg = ball_cm - BRAKE_CM + ROLL_AHEAD_CM - ROLL_LAG_CM
        leg, done = round(min(self.FAST_MAX_CM, leg), 1), drive.done_cm + gone
        self._rolling = None
        if not self.car.start_drive(leg, 100, 3):
            return
        if self._motion is not None:
            self._motion = ("drive", round(done + leg, 1), self._motion[2])
        self._rolling = Rolling(now, self.car.position()[:2], leg, True, ball_cm, sure, done_cm=done)
        self.log.append(f"  fast   : the ball looks {ball_cm:.0f} cm off: {leg:g} cm more at 100%, without slowing")

    def _correct(self, now, drive, gone, near):
        """The sensor sees the ball nearer, or farther, than the slow part was planned for."""
        expected = drive.ball_cm - gone
        tol = max(self.AGREE_CM, self.AGREE_FRACTION * expected)
        if drive.sure and abs(near - expected) > tol:
            if near <= BRAKE_CM and near < expected:
                self._brake(now, f"the sensor reads {near:.1f} cm, much nearer than the ball")
            return                                           # (beyond the ball: the camera is believed)
        left = round(near - self.spot.ultrasonic_cm - ROLL_LAG_CM, 1)
        if abs(left - (drive.cm - gone)) <= self.CORRECT_CM:
            return
        if left < self.HOP_MIN_CM:
            return self._brake(now, f"the sensor reads {near:.1f} cm")
        self._roll_on(now, drive.done_cm + gone, left, near, True, drive.corrections + 1)

    def _roll_on(self, now, done, left, ball_cm, sure, corrections):
        """Send `left` cm at 50% while the car drives: it only changes its speed. Refused: the running drive ends by itself."""
        self._rolling = None
        if not self.car.start_drive(left, 50, 3):
            return
        if self._motion is not None:
            self._motion = ("drive", round(done + left, 1), self._motion[2])       # the log tells of the whole drive
        self._rolling = Rolling(now, self.car.position()[:2], left, False, ball_cm, sure, done_cm=done, corrections=corrections)
        self.log.append(f"  slow   : {left:g} cm more at 50%, without stopping "
                        f"({'by the sensor' if corrections else 'as planned'})")

    def _brake(self, now, why):
        self._rolling = None
        self.log.append(f"  brake  : {why}: stopping, then looking again")
        self.car.stop()
        self._ready_since, self._state = now + self.BRAKE_ROLL_S, "deciding"

    def looking(self):
        """Is the car standing, looking at the floor for what to do next (not driving, turning, picking or checking)?"""
        return self.active and self._state == "deciding"

    def _tick_picking(self, now):
        self.player.tick(now)
        if self.player.active:
            return
        if self.player.ok:
            self._state, self._verify_since, self.status = "verifying", now, "Checking the pick"
            self._look_from = None
        else:
            self.abort(self.player.status)

    def _tick_verifying(self, now):
        """The move is done: did it pick the ball up? The gripper sensor says so, whatever else the camera sees (a pick-up move run
        again would open the jaws and drop a ball that is held). Without a reading from it, the camera judges: a ball still lying
        on the floor means it missed (or rolled away). After a miss: back up and try again."""
        if now >= self._verify_since + self.GRIP_LOOK_S:
            holds = self.world.gripper_holds(self._verify_since + self.FRAME_AFTER_S)
            if holds is not None:
                self.status = "Checking the pick"
                self.log.append(f"  check  : the gripper {'holds a ball' if holds else 'is empty'}")
                self._log_scene(now, self.world.ball(), self.world.reading())
                return self._finish_ok() if holds else self._missed(now)
        if self._camera_dead(now, self._verify_since):
            return self.abort("no new camera frame")
        if self._camera_paused(now, self._verify_since):
            self._look_from = None                   # start looking again when it is back
            return
        frame = self.world.frame_stamp()
        if frame is None or frame < self._verify_since + self.FRAME_AFTER_S:
            return                                   # no picture taken since the move: "no ball seen" would prove nothing
        if self._look_from is None:
            self._look_from = frame
        if now < self._verify_since + self.VERIFY_S or frame - self._look_from < self.VERIFY_LOOK_S:
            return
        self.status = "Checking the pick"
        seen = self.world.balls_seen_since(self._verify_since + self.FRAME_AFTER_S)
        found = "a ball is still on the floor" if seen >= self.MISS_FRAMES else "no ball left on the floor"
        self.log.append(f"  check  : {found} (seen in {seen} pictures after the move)")
        self._log_scene(now, self.world.ball(), self.world.reading())
        if seen < self.MISS_FRAMES:
            return self._finish_ok()
        self._missed(now)

    def _missed(self, now):
        """The pick did not get the ball: back up and approach again, unless that was the last attempt."""
        if self.attempts >= self.MAX_ATTEMPTS:
            return self.abort(f"missed {self.attempts} times", show=False)      # the check just wrote where things stood
        self.attempts += 1
        self._decisions, self._started, self._last_ball_seen = 0, now, now
        self._recoveries, self._drove_forward = 0, False
        if not self._start_drive(-self.RETRY_BACK_CM, 50):
            return self.abort("could not start the drive")
        self._state = "moving"
        self.status = f"Missed: backing up, attempt {self.attempts} of {self.MAX_ATTEMPTS}"

    def _silent_for(self, now, since):
        """Seconds without a camera picture, counted from `since` (when the car last stood still: it is not held against the
        camera that it drops out while the car drives)."""
        frame = self.world.frame_stamp()
        return now - max(self._started, since, self._started if frame is None else frame)

    def _camera_dead(self, now, since):
        return self._silent_for(now, since) > self.CAMERA_WAIT_S

    def _camera_paused(self, now, since):
        """True while there is no fresh picture to judge by (the car stays where it is). Writes the longer pauses in the log."""
        silent = self._silent_for(now, since)
        if silent > self.FRAME_STALE_S:
            if self._paused_since is None:
                self._paused_since = now - silent
                self.log.append(f"  waiting: no camera picture for {silent:.1f} s, the car stands still")
                self.status = "Waiting for the camera"
            return True
        if self._paused_since is not None:
            self.log.append(f"  waiting: the camera is back after {now - self._paused_since:.1f} s")
            self._paused_since, self._eyes_since = None, now
        return False

    def _tick_deciding(self, now):
        if self._camera_dead(now, self._ready_since):
            return self.abort("no new camera frame")
        reading = self.world.reading()
        silent = now - (self._started if reading is None else reading.stamp)
        if silent > self.READING_STALE_S:
            if silent > self.READING_WAIT_S:
                return self.abort("no distance readings")
            if not self._reading_wait_logged:
                self._reading_wait_logged = True
                self.log.append(f"  waiting: no distance reading for {silent:.1f} s, the car stands still")
            return
        if self._reading_wait_logged:
            self._reading_wait_logged = False
            self.log.append("  waiting: the distance readings are back")
        if self._camera_paused(now, self._ready_since):
            return
        ball = self.world.ball()
        if ball is not None:
            self._last_ball_seen = now
        elif self._too_close(now, reading):
            return self._back_up_to_look(now, reading.cm)
        elif now - max(self._last_ball_seen, self._ready_since, self._eyes_since) > self.no_ball_s:   # while standing, and seeing
            self.log.append(f"  lost   : no ball for {self.no_ball_s:g} s standing; drove forward at one: "
                            f"{'yes' if self._drove_forward else 'no'}; back-ups used {self._recoveries} of {self.MAX_RECOVERS}; "
                            f"{front_text(reading)}")
            if self._recoveries and reading is not None and reading.cm is not None \
                    and reading.cm < self.spot.pick_max + self.IN_THE_WAY_CM:
                if self._recoveries >= self.MAX_RECOVERS:
                    return self.abort("something is closer than the ball")     # backed off, no ball, and still something there
                return self._back_up_to_look(now, None)      # it may be the ball itself, still under the camera: farther back
            if self._drove_forward and self._recoveries < self.MAX_RECOVERS:
                return self._back_up_to_look(now, None)       # we drove at it and now cannot see it: probably right under the nose
            return self._search(now)
        if ball is None or reading is None or ball.stamp < self._ready_since + self.FRAME_AFTER_S \
                or reading.stamp < self._ready_since + self.READING_AFTER_S:
            return                                  # wait for a picture and a reading taken while the car stood still
        if self._decisions >= self.MAX_DECISIONS:
            return self.abort("too many steps")
        self._decisions += 1
        self._log_result()
        self.log.append(f"step {self._decisions}, attempt {self.attempts}, {now - self._pressed:.0f} s after Collect was pressed")
        self._log_scene(now, ball, reading)
        self._act(now, *self._decide(ball, reading.cm))

    # -- too close to see --
    def _too_close(self, now, reading):
        """The camera cannot see a ball a few cm away. No ball in view, and the sensor (read while standing still) says something is
        closer than the pick range, for long enough that it is not just a flicker."""
        return (reading is not None and reading.cm is not None and reading.cm < self.spot.pick_min
                and reading.stamp >= self._ready_since + self.READING_AFTER_S
                and now - max(self._ready_since, self._started, self._eyes_since) >= self.BLIND_WAIT_S
                and self._recoveries < self.MAX_RECOVERS)

    def _back_up_to_look(self, now, cm):
        """Reverse so the ball comes back into the camera's view. `cm` = the close sensor reading, None when the ball is just lost."""
        if cm is not None and cm < self.spot.pick_min:
            back, why = min(self.HOP_MAX_CM, self.spot.ultrasonic_cm - cm + self.TOO_CLOSE_EXTRA_CM), f"sensor {cm:.1f} cm"
        else:
            back, why = self.RECOVER_BACK_CM, "not in view after driving at it"
        back = round(back, 1)
        self._recoveries += 1
        self._log_result()
        self._log_scene(now, None, self.world.reading())
        self.log.append(f"no ball ({why}): backing up {back:g} cm to look again, try {self._recoveries} of {self.MAX_RECOVERS}")
        if not self._start_drive(-back, 50):
            return self.abort("could not start the drive")
        self._last_ball_seen = now
        self._state, self.status = "moving", f"Cannot see the ball: backing up {back:g} cm"

    # -- no ball anywhere in view --
    def _search(self, now):
        """Turn a step to the left and look again; after once round there is no ball to be had. The car does not drive off to
        look elsewhere."""
        if self._searched >= self.search_turns or (self._searched and self.leave_search is not None and self.leave_search()):
            return self.abort("no more balls")
        self._searched += 1
        self._log_result()
        self._log_scene(now, None, self.world.reading())
        self.log.append(f"no ball in view: looking for a ball, turning left {self.SEARCH_STEP_DEG:g} deg "
                        f"(turn {self._searched} of {self.search_turns})")
        before = self.world.telemetry()
        if not self.car.start_turn(self.SEARCH_STEP_DEG):
            return self.abort("could not start the turn", show=False)
        self._motion = ("turn", self.SEARCH_STEP_DEG, before)
        self._started = self._last_ball_seen = now          # the time limit is for getting to a ball, not for looking
        self._drove_forward, self._last_ball = False, None
        self._state, self.status = "moving", f"Looking for a ball: turn {self._searched} of {self.search_turns}"

    # -- the decision table: returns (action, value, speed, why) --
    def _decide(self, ball, r):
        spot = self.spot
        c = self.world.camera_cm(ball)
        pick = spot.ultrasonic_cm
        tol = None if c is None else max(self.AGREE_CM, self.AGREE_FRACTION * c)
        # closer than the pick range (and not something in front of a farther ball): this close the picture jumps about, so
        # back off first and aim from there
        if r is not None and r < spot.pick_min and not (c is not None and r < c - tol):
            return "drive", -max(self.HOP_MIN_CM, pick - r), 50, "too close to aim or pick"
        if r is not None and abs(ball_angle_deg(ball.x_ratio)) <= self.SENSOR_SEES_DEG:
            distance, source = r, "sensor"
        elif c is not None:
            distance, source = c, "camera"
        else:
            distance, source = self.ASSUMED_CM, "assumed"
        need = turn_to_ball(ball.x_ratio, distance, spot.x_ratio, pick)
        if abs(need) > self.TURN_TOL_DEG:
            why = (f"the ball needs {abs(need):.1f} deg, plus {self.TURN_SHORT_DEG:.1f} because the car stops short; "
                   f"distance {distance:.0f} cm ({source})")
            return "turn", need + math.copysign(self.TURN_SHORT_DEG, need), 0, why
        agree = c is None or r is None or abs(r - c) <= tol
        slow = lambda cm: round(max(self.HOP_MIN_CM, cm), 1)
        # at 100% only while nothing near is read, and only as far as where the slow part is to begin
        def fast(ball_cm, sure=True):
            """The drive at 100% toward a ball thought to be ball_cm off. It is slowed down where the ball is BRAKE_CM away, which is
            ROLL_AHEAD_CM before it would end by itself: so it is that much longer."""
            cm = ball_cm - BRAKE_CM
            if cm < self.MIN_FAST_CM or (r is not None and r <= BRAKE_CM):
                return None
            cm += ROLL_AHEAD_CM
            self._plan = (ball_cm, sure)
            return round(min(self.FAST_MAX_CM, cm), 1)
        if r is not None and spot.pick_min <= r <= spot.pick_max:
            if not agree:
                return "stop", f"the sensor says {r:.0f} cm but the camera says {c:.0f} cm", 0, ""
            return "pick", 0, 0, f"front {r:.1f} cm is in the pick range {spot.pick_min:.0f}-{spot.pick_max:.0f} cm"
        if r is not None and r < spot.pick_min:
            if self._recoveries < self.MAX_RECOVERS:      # another ball under the camera, often: back off and see
                return "back off", r, 0, ""
            return "stop", "something is closer than the ball", 0, ""
        if r is not None and r <= self.FAR_CM:
            if agree:
                why = f"{r - pick:.0f} cm left to the pick distance"
                cm = fast(r)
                return ("drive", cm, 100, why) if cm else ("drive", slow(r - pick), 50, why)
            if r < c:
                return "stop", "something is closer than the ball", 0, ""
        if c is not None:
            why = "by the camera estimate"
            cm = fast(c - self.CAMERA_MARGIN_CM)
            return ("drive", cm, 100, why) if cm else ("drive", slow(c - pick - self.CAMERA_MARGIN_CM), 50, why)
        size = max(ball.width, ball.height)
        if not size:
            return "drive", self.BLIND_HOP_CM, 50, "beyond the sensor: a short blind hop"
        least = self.SIZE_CM_PX / size                # the ball is at least this far, by how small it looks
        why = f"beyond the sensor: the ball is {size:.0f} px wide, so at least {least:.0f} cm away"
        cm = fast(least, sure=False)
        return ("drive", cm, 100, why) if cm else ("drive", round(max(self.BLIND_HOP_CM, least - pick), 1), 50, why)

    def _act(self, now, action, value, speed, why):
        if action == "back off":
            self.log.append(f"  decided: something at {value:.1f} cm, nearer than the ball seen: backing off to see what it is")
            return self._back_up_to_look(now, value)
        if action == "stop":
            self.log.append(f"  decided: stop - {value}")
            return self.abort(value, show=False)
        if action == "turn":
            self.log.append(f"  decided: turn {self._side(value)} {abs(value):.1f} deg ({why})")
            before = self.world.telemetry()
            if not self.car.start_turn(value):
                return self.abort("could not start the turn", show=False)
            self._motion = ("turn", value, before)
            self._state, self.status = "moving", f"Turning {value:+.0f} deg"
        elif action == "drive":
            self.log.append(f"  decided: drive {'forward' if value > 0 else 'back'} {abs(value):.1f} cm at {speed}% ({why})")
            if not self._start_drive(value, speed):
                return self.abort("could not start the drive", show=False)
            if value > 0:
                self._drove_forward, self._searched = True, 0      # getting to a ball: a later search starts from the beginning
            self._state, self.status = "moving", f"Driving {value:+.0f} cm"
        else:
            self.log.append(f"  decided: pick up ({why})")
            self._searched = 0
            self.player.start(self.move, now)
            self._state, self.status = "picking", "Picking up"

    def _start_drive(self, cm, speed):
        before = self.world.telemetry()
        if not self.car.start_drive(cm, speed, 3):
            x, y, heading = self.car.position()
            self.log.append(f"  refused: drive {cm:+.1f} cm from x {x:.0f}, y {y:.0f} cm, heading {heading:+.0f}: "
                            f"{getattr(self.car, 'why', '') or 'no reason given'}")
            return False
        self._motion = ("drive", cm, before)
        self._rolling = Rolling(self._now, self.car.position()[:2], cm, True, *self._plan) if speed > 50 and cm > 0 else None
        return True

    # -- the log: what the camera and the sensors saw, and what the car then did --
    @staticmethod
    def _side(deg):
        return "left" if deg > 0 else "right"

    def _camera_text(self, now, ball):
        if ball is None:
            last = self._last_ball
            if last is None:
                return "no ball in view; none seen yet"
            return f"no ball in view; last seen {last.x_ratio * 100:.0f}% across, {max(0.0, now - last.stamp):.1f} s ago"
        offset = (ball.x_ratio - self.spot.x_ratio) * 100
        line = "on the grab line" if abs(offset) < 0.5 else f"{abs(offset):.0f}% {'right' if offset > 0 else 'left'} of the grab line"
        parts = [f"ball {ball.x_ratio * 100:.0f}% across ({line})"]
        if ball.width:
            parts.append(f"box {ball.width:.0f}x{ball.height:.0f} px")
        if ball.bottom_ratio is not None:
            parts.append(f"bottom edge {ball.bottom_ratio * 100:.0f}% down")
        if ball.confidence:
            parts.append(f"sure {ball.confidence * 100:.0f}%")
        parts.append(f"{ball.in_view} ball{'s' if ball.in_view != 1 else ''} in view")
        text = ", ".join(parts)
        spread = self.world.ball_spread(self._ready_since + self.FRAME_AFTER_S)
        if spread:
            text += f"; across in the last {spread[2]} pictures: {spread[0] * 100:.0f}-{spread[1] * 100:.0f}%"
        return text

    def _log_scene(self, now, ball, reading):
        self.log.append(f"  camera : {self._camera_text(now, ball)}")
        t = self.world.telemetry()
        x, y, _ = self.car.position()
        parts = [f"at x {x:.0f}, y {y:.0f} cm", front_text(reading), f"gripper {t.gripper}"]
        estimate = None if ball is None else self.world.camera_cm(ball)
        if estimate is not None:
            parts.insert(1, f"camera estimate {estimate:.1f} cm")
        if t.heading is not None:
            parts.append(f"heading {t.heading:+.1f}")
        if t.left_cm is not None:
            parts.append(f"wheels L {t.left_cm:.1f} R {t.right_cm:.1f} cm")
        self.log.append(f"  sensors: {', '.join(parts)}")

    def _log_result(self):
        """What the last turn or drive really did, by the gyro and the wheel encoders."""
        if self._motion is None:
            return
        (kind, value, before), self._motion = self._motion, None
        after = self.world.telemetry()
        turned = None if before.heading is None or after.heading is None else after.heading - before.heading
        wheels = None
        if before.left_cm is not None and after.left_cm is not None:
            wheels = f"wheels L {after.left_cm - before.left_cm:+.1f} R {after.right_cm - before.right_cm:+.1f} cm"
        if kind == "turn":
            asked = f"(asked {self._side(value)} {abs(value):.1f})"
            text = (f"the turn ended {asked}, no gyro reading" if turned is None else
                    f"turned {self._side(turned)} {abs(turned):.1f} deg {asked}")
            parts = [text, wheels]
        else:
            heading = None if turned is None else f"heading moved {self._side(turned)} {abs(turned):.1f} deg"
            parts = [f"drove (asked {value:+.1f} cm)", wheels, heading]
        self.log.append(f"  result : {'; '.join(part for part in parts if part)}")
