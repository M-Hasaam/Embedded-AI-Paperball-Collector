"""Collect, after the pick: take the ball to where it is to be released - back to where Collect was started, or to the edge of the
goal area - and release it there. Like ball_approach.py this only decides things, without any screen or Bluetooth code, so tests
drive it by hand.

  backing     (goal area, when the car is too close to it) it first drives straight out
  returning   the car drives straight to the place and turns to the heading wanted there. When something close ahead stops it
              near the start, that is close enough: it rests, then turns to the heading itself (turning)
  adjusting   (goal area) it arrived closer to the area than it may stand: it backs out before it releases
  checking    arrived: the gripper sensor must not say the jaws are empty
  releasing   the release move is played
  clearing    (goal area) it drives straight back, so that nothing swings into the area when the car turns next
"""
import math


class Delivery:
    """car: start_return(x, y, heading[, stage]), start_drive(cm, speed, assist), position(), start_turn(deg), motion_active(),
    motion_ok(), failure(), stop(), connected(). world: gripper_holds(since). player: a moves.MovePlayer.
    home: (x, y, heading) the car is to stand at to release. goal: that place is at the goal area, not at the start."""

    MAX_TIME_S = 120.0
    ARRIVED_AFTER_S = 0.3        # only a gripper reading taken this long after arriving counts ...
    CHECK_S = 0.8                # ... and it is judged this long after arriving ...
    CHECK_WAIT_S = 1.5           # ... or, with no reading by then, the ball is released all the same
    NEAR_START_CM = 30.0         # stopped by an obstacle this near the start (the path's limit is 20 cm ahead) = close enough
    REST_S = 0.6                 # ... then the car rests this long before it turns
    SAME_WAY_DEG = 3.0           # a heading this close to the starting one needs no turn
    MAX_BACK_OUTS = 2            # tries at getting clear of the goal area on arrival

    def __init__(self, world, car, player, release_move, home, goal=False, near_cm=None, back_off_cm=0.0, back_first_cm=0.0,
                 stage_cm=0.0, way_out=None, max_time_s=None):
        """near_cm: an obstacle this near the place counts as arrived (0 = never). back_off_cm: drive back this far after the
        release. back_first_cm: drive this far (signed) before setting off. stage_cm: end the way there with a straight stretch of
        this length, so that a long drive's overshoot cannot carry the car past the place. way_out(): asked on arrival, the
        straight drive (signed cm) that would take the car clear of the goal area, 0 when it stands clear."""
        self.world, self.car, self.player, self.release_move, self.home = world, car, player, release_move, home
        self.goal, self.near_cm = goal, self.NEAR_START_CM if near_cm is None else near_cm
        self.back_off_cm, self.back_first_cm, self.stage_cm = back_off_cm, back_first_cm, stage_cm
        self.way_out, self._back_outs = way_out, 0
        self.max_time_s = self.MAX_TIME_S if max_time_s is None else max_time_s
        self.active, self.ok, self.status, self.log = False, None, "Not started", []
        self._state = "returning"
        self._started = self._arrived = 0.0

    def start(self, now):
        if self.active:
            return False
        self.active, self.ok, self.log = True, None, []
        self._state, self._started, self._back_outs = "returning", now, 0
        x, y, heading = self.home
        self.status = "Taking the ball to the goal area" if self.goal else "Bringing the ball back"
        place = "driving to the goal area" if self.goal else "driving back to where Collect started"
        self.log.append(f"  return : {place} (x {x:.0f}, y {y:.0f} cm, heading {heading:.0f})")
        if self.back_first_cm and self.car.connected():
            self.log.append(f"  return : too close to the goal area, backing out {abs(self.back_first_cm):.0f} cm first")
            if not self.car.start_drive(self.back_first_cm, 50, 3):
                self.abort("could not back away from the goal area, the ball was not released")
                return False
            self._state = "backing"
            return True
        return self._set_off()

    def _set_off(self):
        stage = (self.stage_cm,) if self.stage_cm else ()
        if not self.car.connected() or not self.car.start_return(*self.home, *stage):
            self.abort("could not drive back, the ball was not released" if not self.goal else
                       "could not drive to the goal area, the ball was not released")
            return False
        self._state = "returning"
        return True

    def abort(self, reason):
        if not self.active:
            return
        self.active, self.ok, self.status = False, False, f"Stopped: {reason}"      # inactive first: stopping the car calls back
        self.car.stop()
        if self.player.active:
            self.player.abort(reason)

    def _back(self, now):
        """At the place, facing the way wanted there. The runner counts a place as reached a few cm either side of it, so a car
        that came too close to the goal area backs out first."""
        short = 0.0 if self.way_out is None else self.way_out()
        if short is None:
            return self.abort("too close to the goal area with no way to back out, the ball was not released")
        if short:
            if self._back_outs >= self.MAX_BACK_OUTS:
                return self.abort("still too close to the goal area, the ball was not released")
            self._back_outs += 1
            self.log.append(f"  return : too close to the goal area, backing out {abs(short):g} cm")
            if not self.car.start_drive(short, 50, 3):
                return self.abort("could not back out of the goal area, the ball was not released")
            self._state, self.status = "adjusting", "Backing out of the goal area"
            return
        self._state, self._arrived = "checking", now
        self.status = "At the goal area" if self.goal else "Back at the start"
        self.log.append("  return : at the goal area" if self.goal else "  return : back at the start")

    def releasing(self):
        """Is the ball being let go, or already gone? An empty gripper is then as it should be."""
        return self._state in ("releasing", "clearing")

    def tick(self, now):
        if not self.active:
            return
        if not self.car.connected():
            return self.abort("the car disconnected")
        if now - self._started > self.max_time_s:
            return self.abort("bringing the ball back took too long")
        if self._state == "backing":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self.abort("could not back away from the goal area, the ball was not released")
            self._set_off()
        elif self._state == "adjusting":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self.abort("could not back out of the goal area, the ball was not released")
            self._back(now)
        elif self._state == "clearing":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self.abort("the ball is released, but the car could not back away from the goal area")
            self._done()
        elif self._state == "returning":
            if self.car.motion_active():
                return
            if self.car.motion_ok():
                return self._back(now)
            why = self.car.failure()
            x, y, _ = self.car.position()
            off = math.hypot(x - self.home[0], y - self.home[1])
            if "obstacle" not in why or self.near_cm <= 0 or off > self.near_cm:
                return self.abort(f"could not drive back, the ball was not released ({why})")
            self._state, self._arrived, self.status = "resting", now, "Near the start"
            self.log.append(f"  return : something is close ahead, {off:.0f} cm from the start: close enough")
        elif self._state == "resting":
            if now < self._arrived + self.REST_S:
                return
            turn = (self.home[2] - self.car.position()[2] + 180.0) % 360.0 - 180.0
            if abs(turn) <= self.SAME_WAY_DEG:
                return self._back(now)
            if not self.car.start_turn(turn):
                return self.abort("could not turn to the starting direction, the ball was not released")
            self._state, self.status = "turning", "Turning to the starting direction"
        elif self._state == "turning":
            if self.car.motion_active():
                return
            if not self.car.motion_ok():
                return self.abort(f"could not turn to the starting direction, the ball was not released ({self.car.failure()})")
            self._back(now)
        elif self._state == "checking":
            if now < self._arrived + self.CHECK_S:
                return
            holds = self.world.gripper_holds(self._arrived + self.ARRIVED_AFTER_S)
            if holds is None and now < self._arrived + self.CHECK_WAIT_S:
                return
            if holds is False:
                return self.abort("the gripper is empty: the ball was lost on the way back")
            self.log.append("  release: releasing the ball" + ("" if holds else " (no gripper reading)"))
            if not self.player.start(self.release_move, now):
                return self.abort("could not play the release move")
            self._state, self.status = "releasing", "Releasing the ball"
        else:
            self.player.tick(now)
            if self.player.active:
                return
            if not self.player.ok:
                return self.abort(self.player.status)
            if not self.back_off_cm:
                return self._done()
            self.log.append(f"  release: backing away {self.back_off_cm:g} cm")
            if not self.car.start_drive(-self.back_off_cm, 50, 3):
                return self.abort("the ball is released, but the car could not back away from the goal area")
            self._state, self.status = "clearing", "Backing away from the goal area"

    def _done(self):
        self.active, self.ok = False, True
        self.status = "Done: released in the goal area" if self.goal else "Done: brought back and released"
        self.log.append("  release: the ball is released in the goal area" if self.goal else
                        "  release: the ball is released at the start")
