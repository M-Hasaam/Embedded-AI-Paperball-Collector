"""Collect, after the pick: take the ball back to where Collect was started and release it there. Like ball_approach.py this only
decides things, without any screen or Bluetooth code, so tests drive it by hand.

  returning   the car drives straight back to the place and turns to the heading it had there. When something close ahead stops
              it near the place, that is close enough: it rests, then turns to the heading itself (turning)
  checking    arrived: the gripper sensor must not say the jaws are empty
  releasing   the release move is played
"""
import math


class Delivery:
    """car: start_return(x, y, heading), position(), start_turn(deg), motion_active(), motion_ok(), failure(), stop(), connected().
    world: gripper_holds(since). player: a moves.MovePlayer. home: (x, y, heading) of the car when Collect was pressed."""

    MAX_TIME_S = 120.0
    ARRIVED_AFTER_S = 0.3        # only a gripper reading taken this long after arriving counts ...
    CHECK_S = 0.8                # ... and it is judged this long after arriving ...
    CHECK_WAIT_S = 1.5           # ... or, with no reading by then, the ball is released all the same
    NEAR_START_CM = 30.0         # stopped by an obstacle this near the start (the path's limit is 20 cm ahead) = close enough
    REST_S = 0.6                 # ... then the car rests this long before it turns
    SAME_WAY_DEG = 3.0           # a heading this close to the starting one needs no turn

    def __init__(self, world, car, player, release_move, home):
        self.world, self.car, self.player, self.release_move, self.home = world, car, player, release_move, home
        self.active, self.ok, self.status, self.log = False, None, "Not started", []
        self._state = "returning"
        self._started = self._arrived = 0.0

    def start(self, now):
        if self.active:
            return False
        self.active, self.ok, self.log = True, None, []
        self._state, self._started = "returning", now
        x, y, heading = self.home
        self.status = "Bringing the ball back"
        self.log.append(f"  return : driving back to where Collect started (x {x:.0f}, y {y:.0f} cm, heading {heading:.0f})")
        if not self.car.connected() or not self.car.start_return(x, y, heading):
            self.abort("could not drive back, the ball was not released")
            return False
        return True

    def abort(self, reason):
        if not self.active:
            return
        self.active, self.ok, self.status = False, False, f"Stopped: {reason}"      # inactive first: stopping the car calls back
        self.car.stop()
        if self.player.active:
            self.player.abort(reason)

    def _back(self, now):
        """At the start, facing the way it started."""
        self._state, self._arrived, self.status = "checking", now, "Back at the start"
        self.log.append("  return : back at the start")

    def tick(self, now):
        if not self.active:
            return
        if not self.car.connected():
            return self.abort("the car disconnected")
        if now - self._started > self.MAX_TIME_S:
            return self.abort("bringing the ball back took too long")
        if self._state == "returning":
            if self.car.motion_active():
                return
            if self.car.motion_ok():
                return self._back(now)
            why = self.car.failure()
            x, y, _ = self.car.position()
            off = math.hypot(x - self.home[0], y - self.home[1])
            if "obstacle" not in why or off > self.NEAR_START_CM:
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
            self.active, self.ok, self.status = False, True, "Done: brought back and released"
            self.log.append("  release: the ball is released at the start")
