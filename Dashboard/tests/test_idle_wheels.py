"""Counts that change while nothing drives the car are left out, unless bypassed."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.idle_wheels import IdleWheels  # noqa: E402


class IdleWheelsTest(unittest.TestCase):
    def test_counts_while_stopped_are_ignored_and_counts_while_driving_kept(self):
        wheels = IdleWheels()
        self.assertEqual(wheels.feed(0.0, 0.0, 10.0), (0.0, 0.0, False))
        self.assertEqual(wheels.feed(-900.0, 0.0, 11.0), (0.0, 0.0, True))
        wheels.driving(12.0)
        self.assertEqual(wheels.feed(-910.0, -10.0, 12.5), (-10.0, -10.0, False))
        self.assertEqual(wheels.feed(-911.0, -11.0, 13.4), (-11.0, -11.0, False))     # still rolling on
        self.assertEqual(wheels.feed(-950.0, -11.0, 20.0), (-11.0, -11.0, True))

    def test_the_bypass_counts_everything(self):
        wheels = IdleWheels()
        wheels.feed(0.0, 0.0, 10.0)
        self.assertEqual(wheels.feed(5.0, 5.0, 30.0, count_all=True), (5.0, 5.0, False))


if __name__ == "__main__":
    unittest.main()
