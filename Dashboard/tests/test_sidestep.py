"""Stepping round an obstacle: sideways, look at the target, on past the corner; or the other side; or give up."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.ball_approach import Reading  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.fence import Fence  # noqa: E402
from helpers.goal_area import forward  # noqa: E402
from helpers.sidestep import Sidestep  # noqa: E402
from helpers.travel import RoundingCar  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402


class Car:
    """Moves at once when told to; the test may make a return drive fail."""

    def __init__(self):
        self.x = self.y = self.h = 0.0
        self.calls, self.busy, self.good, self.why = [], False, True, ""
        self.returns_fail = 0                       # how many return drives end at an obstacle

    def position(self):
        return self.x, self.y, self.h

    def connected(self):
        return True

    def start_turn(self, deg):
        self.calls.append(("turn", round(deg)))
        self.h = (self.h + deg + 180) % 360 - 180
        self.busy, self.good = True, True
        return True

    def start_drive(self, cm, speed, assist):
        self.calls.append(("drive", round(cm)))
        fx, fy = forward(self.h)
        self.x, self.y = self.x + fx * cm, self.y + fy * cm
        self.busy, self.good = True, True
        return True

    def start_return(self, x, y, heading, *stage):
        self.calls.append(("return", round(x), round(y)))
        self.busy = True
        self.good = self.returns_fail <= 0
        self.why = "" if self.good else "Bring back stopped: obstacle ahead"
        self.returns_fail -= 1
        return True

    def motion_active(self):
        busy, self.busy = self.busy, False          # done by the next look
        return busy

    def motion_ok(self):
        return self.good

    def failure(self):
        return self.why

    def stop(self):
        self.calls.append(("stop",))
        self.busy = False


class World:
    """sees(car) answers what the front sensor reads from where the car is."""

    def __init__(self, car, sees):
        self.car, self.sees, self.now, self.ball = car, sees, 0.0, False

    def reading(self):
        return Reading(self.sees(self.car), self.now)

    def ball_ahead(self):
        return self.ball


def wall(until_x):
    """A wall ahead: seen when facing about +y while left of... the car is within `until_x` of the middle."""
    def sees(car):
        facing_it = abs(car.h) < 45
        return 25.0 if facing_it and abs(car.x) < until_x else None
    return sees


class Run(unittest.TestCase):
    def setUp(self):
        self.car, self.now = Car(), 100.0

    def go(self, part, seconds=200.0):
        for _ in range(int(seconds * 10)):
            self.now += 0.1
            self.world.now = self.now
            part.tick(self.now)
            if not (part.active if isinstance(part, Sidestep) else part.motion_active()):
                return
        self.fail("still going")

    def drives(self):
        return [c[1] for c in self.car.calls if c[0] == "drive"]


class SidestepTest(Run):
    def step(self, sees, target=(0.0, 200.0), fence=None):
        self.world = World(self.car, sees)
        side = Sidestep(self.car, self.world, lambda: fence, target)
        self.assertTrue(side.start(self.now))
        self.go(side)
        return side

    def test_it_steps_to_the_side_until_the_way_is_clear_and_once_more(self):
        side = self.step(wall(20.0))
        self.assertIs(side.ok, True, side.status)
        self.assertEqual(self.drives(), [25, 25])                       # clear after one step, and one more past the corner
        self.assertEqual(self.car.calls[0], ("turn", 90))               # dead ahead: left first

    def test_it_goes_to_the_side_the_target_is_on(self):
        self.step(wall(20.0), target=(60.0, 200.0))                     # the target is to the right
        self.assertEqual(self.car.calls[0], ("turn", -90))

    def test_a_wider_obstacle_takes_more_steps(self):
        side = self.step(wall(60.0))
        self.assertIs(side.ok, True)
        self.assertEqual(self.drives(), [25, 25, 25, 25])

    def test_a_blocked_side_is_given_up_for_the_other(self):
        def sees(car):
            if car.h > 45:
                return 20.0                                             # no room to the left, however it swings
            return 25.0 if abs(car.h) < 45 and abs(car.x) < 20 else None

        side = self.step(sees)
        self.assertIs(side.ok, True, side.status)
        self.assertGreater(self.car.x, 25)

    def test_a_step_that_would_lead_toward_the_obstacle_swings_away_from_it(self):
        # found in a run: an obstacle met at an angle, "along it" led gradually into it and a turn there clipped it
        def sees(car):
            if abs(car.h - 90) < 15:
                return 70.0                                             # it is there, along the first direction tried
            return 25.0 if abs(car.h) < 45 and abs(car.x) < 20 else None

        side = self.step(sees)
        self.assertIs(side.ok, True, side.status)
        self.assertEqual(self.car.calls[:2], [("turn", 90), ("turn", 30)])

    def test_a_side_given_up_is_retraced_step_by_step(self):
        # found in a run: one long straight reverse, along the latest heading, went into the wall
        def sees(car):
            if car.h > 45:
                return 20.0 if car.x < -45 else None                    # the left side ends in something after two steps
            return None if car.h < -45 else 25.0

        places, start_drive = [], self.car.start_drive

        def record(cm, speed, assist):
            result = start_drive(cm, speed, assist)
            places.append((cm, (round(self.car.x), round(self.car.y))))
            return result

        self.car.start_drive = record
        self.step(sees)
        self.assertEqual([p for cm, p in places if cm < 0][:2], [(-25, 0), (0, 0)])

    def test_the_fence_closes_a_side_too(self):
        side = self.step(wall(20.0), fence=Fence(CarDims(), area=WorkArea(width=90.0)))
        self.assertIs(side.ok, False)                                   # 45 to either edge: no room for a step
        self.assertEqual(self.drives(), [])

    def test_with_no_way_either_side_it_gives_up_after_a_bounded_number_of_steps(self):
        side = self.step(lambda car: 25.0 if abs(abs(car.h) - 90) > 10 else None)     # blocked whenever it looks ahead
        self.assertIs(side.ok, False)
        self.assertIn("no way round", side.status)
        self.assertLessEqual(len(self.drives()), 4 * Sidestep.MAX_STEPS)            # out and back, both sides

    def test_stop_stays_stopped(self):
        self.world = World(self.car, wall(60.0))
        side = Sidestep(self.car, self.world, lambda: None, (0.0, 200.0))
        side.start(self.now)
        side.abort("stopped by you")
        calls = len(self.car.calls)
        for _ in range(50):
            self.now += 0.1
            side.tick(self.now)
        self.assertEqual((side.active, side.ok, len(self.car.calls)), (False, False, calls))


class RoundingCarTest(Run):
    def travel(self, sees, marks=None, fail=0, ball=False):
        self.world = World(self.car, sees)
        self.world.ball = ball
        self.car.returns_fail = fail
        self.marks = [] if marks is None else marks
        car = RoundingCar(self.car, self.world, lambda: None, self.marks)
        self.assertTrue(car.start_return(0.0, 200.0, 0.0))
        self.go(car)
        return car

    def returns(self):
        return [c for c in self.car.calls if c[0] == "return"]

    def test_a_clear_drive_passes_through(self):
        car = self.travel(lambda c: None)
        self.assertEqual((car.motion_ok(), len(self.returns()), self.drives()), (True, 1, []))

    def test_stopped_by_an_obstacle_it_steps_round_and_drives_on(self):
        car = self.travel(wall(20.0), fail=1)
        self.assertEqual((car.motion_ok(), len(self.returns()), car.blocked), (True, 2, False))
        self.assertTrue(self.drives())

    def test_a_red_line_in_the_way_is_stepped_round_before_driving(self):
        self.travel(wall(20.0), marks=[[0.0, 100.0, 0.0]])
        self.assertEqual(self.car.calls[0][0], "turn")

    def test_after_four_rounds_it_is_blocked(self):
        car = self.travel(wall(20.0), fail=99)
        self.assertEqual((car.motion_ok(), car.blocked, len(self.returns())), (False, True, 5))
        self.assertIn("no way round", car.failure())

    def test_a_ball_in_the_way_leaves_no_red_line(self):
        marks = [[0.0, 60.0, 0.0]]
        self.world = World(self.car, wall(20.0))
        self.world.ball = True
        self.car.returns_fail = 1
        car = RoundingCar(self.car, self.world, lambda: None, marks)
        marks.clear()
        car.start_return(0.0, 200.0, 0.0)
        marks.append([0.0, 40.0, 0.0])                                  # what the runner adds when it stops
        self.go(car)
        self.assertEqual(marks, [])

    def test_its_own_drives_and_turns_are_the_cars(self):
        self.world = World(self.car, lambda c: None)
        car = RoundingCar(self.car, self.world, lambda: None, [])
        car.start_drive(-6.0, 50, 3)
        self.assertTrue(car.motion_active())
        self.assertTrue(car.motion_ok())


if __name__ == "__main__":
    unittest.main()
