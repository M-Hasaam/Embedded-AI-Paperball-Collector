import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from helpers.ball_delivery import Delivery  # noqa: E402
from test_ball_approach import FakePlayer, FakeWorld  # noqa: E402

RELEASE = {"name": "release", "steps": []}
HOME = (12.0, -30.0, 25.0)               # x, y, heading when Collect was pressed


class Car:
    def __init__(self):
        self.calls, self.busy, self.good, self.is_connected, self.can_start = [], False, True, True, True
        self.place, self.why = (100.0, 100.0, 0.0), "Bring back stopped: obstacle ahead"      # far from HOME

    def start_return(self, x, y, heading):
        self.calls.append(("return", x, y, heading))
        self.busy = self.can_start
        return self.can_start

    def motion_active(self):
        return self.busy

    def motion_ok(self):
        return self.good

    def failure(self):
        return self.why

    def position(self):
        return self.place

    def start_turn(self, deg):
        self.calls.append(("turn", round(deg, 1)))
        self.busy, self.good = True, True
        return self.can_start

    def stop(self):
        self.calls.append(("stop",))
        self.busy = False

    def connected(self):
        return self.is_connected


class DeliveryTest(unittest.TestCase):
    def setUp(self):
        self.world, self.car, self.player = FakeWorld(), Car(), FakePlayer()
        self.delivery = Delivery(self.world, self.car, self.player, RELEASE, HOME)
        self.now = 100.0

    def advance(self, seconds):
        for _ in range(int(round(seconds * 10))):
            self.now += 0.1
            self.delivery.tick(self.now)

    def arrive(self, holds=True):
        self.world.holds = holds
        self.assertTrue(self.delivery.start(self.now))
        self.advance(1.0)
        self.car.busy = False
        self.advance(2.0)

    def test_it_drives_back_to_the_start_facing_the_same_way(self):
        self.assertTrue(self.delivery.start(self.now))
        self.assertEqual(self.car.calls, [("return",) + HOME])
        self.advance(5.0)
        self.assertTrue(self.delivery.active)
        self.assertEqual(self.player.started, [])                     # nothing is released on the way

    def test_back_at_the_start_it_releases_the_ball_and_is_done(self):
        self.arrive()
        self.assertEqual(self.player.started, [RELEASE])
        self.assertTrue(self.delivery.active)
        self.player.finish(True)
        self.advance(0.2)
        self.assertIs(self.delivery.ok, True)
        self.assertFalse(self.delivery.active)
        self.assertIn("released", self.delivery.status)

    def test_a_blocked_way_back_stops_without_releasing(self):
        self.delivery.start(self.now)
        self.car.busy, self.car.good = False, False
        self.advance(3.0)
        self.assertIs(self.delivery.ok, False)
        self.assertIn("obstacle", self.delivery.status)
        self.assertEqual(self.player.started, [])
        self.assertIn(("stop",), self.car.calls)

    def stopped_near_the_start(self, place=(14.0, -28.0, -160.0), why="Bring back stopped: obstacle ahead"):
        """The way back ends early: something stands just beyond the starting place."""
        self.world.holds = True
        self.delivery.start(self.now)
        self.advance(1.0)
        self.car.busy, self.car.good, self.car.place, self.car.why = False, False, place, why
        self.advance(1.0)

    def test_stopped_by_something_just_beyond_the_start_it_still_turns_and_releases(self):
        self.stopped_near_the_start()
        self.assertTrue(self.delivery.active)
        self.assertIn(("turn", -175.0), self.car.calls)               # to the starting heading, 25, the short way round
        self.assertEqual(self.player.started, [])                     # not before the turn is over
        self.car.busy = False
        self.advance(2.0)
        self.assertEqual(self.player.started, [RELEASE])
        self.player.finish(True)
        self.advance(0.2)
        self.assertIs(self.delivery.ok, True)
        self.assertTrue(any("close enough" in line for line in self.delivery.log))

    def test_already_facing_the_starting_way_it_does_not_turn(self):
        self.stopped_near_the_start(place=(14.0, -28.0, 26.0))
        self.advance(1.0)
        self.assertNotIn("turn", [c[0] for c in self.car.calls])
        self.assertEqual(self.player.started, [RELEASE])

    def test_stopped_farther_than_30_cm_from_the_start_it_does_not_release(self):
        self.stopped_near_the_start(place=(12.0, 2.0, 25.0))          # 32 cm short
        self.advance(2.0)
        self.assertIs(self.delivery.ok, False)
        self.assertEqual(self.player.started, [])

    def test_being_stopped_by_anything_else_near_the_start_does_not_release(self):
        self.stopped_near_the_start(why="Bring back stopped: aborted by you")
        self.advance(2.0)
        self.assertIs(self.delivery.ok, False)
        self.assertEqual(self.player.started, [])

    def test_a_turn_that_fails_there_releases_nothing(self):
        self.stopped_near_the_start()
        self.car.busy, self.car.good = False, False
        self.advance(2.0)
        self.assertIs(self.delivery.ok, False)
        self.assertEqual(self.player.started, [])

    def test_a_ball_lost_on_the_way_is_not_released(self):
        self.arrive(holds=False)
        self.assertIs(self.delivery.ok, False)
        self.assertIn("empty", self.delivery.status)
        self.assertEqual(self.player.started, [])

    def test_the_gripper_is_read_after_the_car_has_arrived(self):
        self.delivery.start(self.now)
        self.advance(3.0)
        arrived = self.now
        self.car.busy = False
        self.world.holds = True
        self.advance(0.5)
        self.assertEqual(self.player.started, [])                     # not at once
        self.advance(1.0)
        self.assertEqual(self.player.started, [RELEASE])
        self.assertGreaterEqual(self.world.gripper_asked, arrived + 0.3 - 1e-9)

    def test_without_a_gripper_reading_it_releases_all_the_same(self):
        self.arrive(holds=None)
        self.assertEqual(self.player.started, [RELEASE])

    def test_a_release_move_that_fails_is_reported(self):
        self.arrive()
        self.player.finish(False)
        self.advance(0.2)
        self.assertIs(self.delivery.ok, False)

    def test_stopping_it_stops_the_car_and_the_move(self):
        self.arrive()
        self.delivery.abort("stopped by you")
        self.assertFalse(self.delivery.active)
        self.assertEqual(self.player.aborted, ["stopped by you"])
        self.assertIn(("stop",), self.car.calls)

    def test_a_lost_connection_stops_it(self):
        self.delivery.start(self.now)
        self.car.is_connected = False
        self.advance(0.2)
        self.assertIs(self.delivery.ok, False)

    def test_a_return_that_cannot_start_says_so(self):
        self.car.can_start = False
        self.assertFalse(self.delivery.start(self.now))
        self.assertIs(self.delivery.ok, False)
        self.assertIn("drive back", self.delivery.status)

    def test_it_gives_up_after_a_long_time(self):
        self.delivery.start(self.now)
        self.now += Delivery.MAX_TIME_S + 1
        self.delivery.tick(self.now)
        self.assertIs(self.delivery.ok, False)

    def test_the_log_tells_what_happened(self):
        self.arrive()
        self.player.finish(True)
        self.advance(0.2)
        text = "\n".join(self.delivery.log)
        for part in ("driving back", "back at the start", "releasing", "released"):
            self.assertIn(part, text)


if __name__ == "__main__":
    unittest.main()
