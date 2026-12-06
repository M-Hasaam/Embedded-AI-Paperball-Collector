"""Releasing at a place outside the arena: from the goal node, aimed by a marker behind it, then straight back."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.ball_delivery import Delivery  # noqa: E402


class Car:
    def __init__(self):
        self.calls = []

    def connected(self):
        return True

    def start_return(self, *place):
        self.calls.append(("return", place))
        return True

    def start_drive(self, cm, speed, assist):
        self.calls.append(("drive", cm))
        return True

    def start_turn(self, deg):
        self.calls.append(("turn", round(deg)))
        return True

    def motion_active(self):
        return False

    def motion_ok(self):
        return True

    def position(self):
        return 0.0, 0.0, 0.0

    def stop(self):
        pass


class World:
    def gripper_holds(self, since):
        return True


class Player:
    active, ok = False, True

    def start(self, move, now):
        return True

    def tick(self, now):
        pass


class DropPoint(unittest.TestCase):
    def run_it(self, views):
        car = Car()
        aim = dict(car=car, sight=lambda: views[0] if len(views) == 1 else views.pop(0), gap=46.0, run=19.0)
        delivery = Delivery(World(), car, Player(), {}, (0.0, 0.0, 0.0), goal=True, near_cm=0.0, aim=aim)
        delivery.start(0.0)
        for i in range(1, 80):
            delivery.tick(i * 0.5)
        return car, delivery

    def test_it_aims_drives_in_releases_and_backs_straight_out(self):
        car, delivery = self.run_it([(65.0, 10.0), (66.0, 0.0)])
        self.assertTrue(delivery.ok, delivery.status)
        self.assertEqual(car.calls[1:], [("turn", -9), ("drive", 20.0), ("drive", -20.0)])

    def test_without_the_marker_it_looks_both_ways_and_keeps_the_ball(self):
        car, delivery = self.run_it([None])
        self.assertIn("still held", delivery.status)
        self.assertEqual(car.calls[1:], [("turn", 20), ("turn", -40)])


if __name__ == "__main__":
    unittest.main()
