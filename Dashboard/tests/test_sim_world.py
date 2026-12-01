import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.goal_area import Goal  # noqa: E402
from helpers.sim_world import SimWorld  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402


def run(world, seconds, watch=None):
    for _ in range(int(round(seconds / 0.05))):
        world.step(0.05)
        if watch is not None:
            watch.append(world.encoder_text().split(",")[-1])


def encoder(world):
    return world.encoder_text().split(",")


class DriveTest(unittest.TestCase):
    def setUp(self):
        self.w = SimWorld(perfect=True)

    def test_a_distance_drive_ends_where_it_says_and_reports_its_state(self):
        states = []
        self.w.command("M50 50 3")
        self.assertEqual(encoder(self.w)[-1], "1")
        run(self.w, 5.0, states)
        self.assertAlmostEqual(self.w.y, 50.0)
        self.assertAlmostEqual(self.w.x, 0.0)
        self.assertEqual(encoder(self.w)[2:], ["50.0", "50.0", "0.0", "0.0", "0"])
        self.assertEqual([s for i, s in enumerate(states) if i == 0 or states[i - 1] != s], ["1", "2", "0"])

    def test_half_speed_takes_twice_as_long(self):
        self.w.command("M30 50 3")
        run(self.w, 1.0)
        self.assertAlmostEqual(self.w.y, 15.0, delta=0.1)

    def test_backward_and_the_encoder_reset(self):
        self.w.command("M-20 100 3")
        run(self.w, 2.0)
        self.assertAlmostEqual(self.w.y, -20.0)
        self.assertEqual(encoder(self.w)[2], "-20.0")
        self.w.command("E")
        self.assertEqual(encoder(self.w)[2], "0.0")

    def test_stop_ends_a_drive_part_way(self):
        self.w.command("M50 50 3")
        run(self.w, 1.0)
        self.w.command("S")
        where = self.w.y
        run(self.w, 2.0)
        self.assertAlmostEqual(self.w.y, where)
        self.assertLess(where, 20.0)
        self.assertEqual(encoder(self.w)[-1], "0")

    def test_driving_by_hand_goes_until_stopped(self):
        self.w.command("P50")
        self.w.command("U")
        run(self.w, 2.0)
        self.w.command("S")
        run(self.w, 1.0)
        self.assertAlmostEqual(self.w.y, 30.0, delta=0.1)


class TurnTest(unittest.TestCase):
    def test_a_turn_ends_on_the_angle_and_the_gyro_says_so(self):
        w = SimWorld(perfect=True)
        w.command("Y90")
        run(w, 0.5)
        self.assertGreater(float(w.mpu_text().split(",")[5]), 50.0)              # turning speed, + = left
        run(w, 1.0)
        self.assertAlmostEqual(w.h, 90.0)
        self.assertTrue(w.mpu_text().startswith("90.0,"), w.mpu_text())
        self.assertEqual(float(w.mpu_text().split(",")[5]), 0.0)
        left, right = float(encoder(w)[2]), float(encoder(w)[3])
        self.assertAlmostEqual(left + right, 0.0, delta=0.2)                     # one wheel forward, one back

    def test_an_imperfect_turn_stops_about_a_degree_short(self):
        for seed in range(6):
            w = SimWorld(seed=seed)
            w.command("Y-90")
            run(w, 2.0)
            self.assertTrue(-89.4 <= w.h <= -88.4, w.h)

    def test_an_imperfect_drive_is_a_few_percent_off_and_the_encoders_tell_the_truth(self):
        for seed in range(6):
            w = SimWorld(seed=seed)
            w.command("M100 100 3")
            run(w, 5.0)
            self.assertTrue(97.0 <= w.y <= 105.0, w.y)
            self.assertAlmostEqual(float(encoder(w)[2]), w.y, delta=0.06)

    def test_zeroing_the_heading(self):
        w = SimWorld(perfect=True)
        w.command("Y90")
        run(w, 1.5)
        w.command("Z")
        self.assertTrue(w.mpu_text().startswith("0.0,"))
        self.assertAlmostEqual(w.h, 90.0)                                        # the car itself has not moved

    def test_a_car_standing_still_does_not_repeat_one_reading(self):
        w = SimWorld(perfect=True)
        first = w.mpu_text()
        self.assertNotEqual(first, w.mpu_text())                                 # else the dashboard calls the sensor stuck


class ArmTest(unittest.TestCase):
    def setUp(self):
        self.w = SimWorld(perfect=True)

    def arm(self, *commands):
        for command in commands:
            self.w.command(command)
        run(self.w, 3.0)

    def test_closing_the_jaws_on_a_ball_at_the_claw_picks_it_up(self):
        self.assertEqual(self.w.claw_point(), (0.0, 21.0))
        self.w.balls = [[1.0, 22.0]]
        self.arm("V2 150 600", "V0 170 600")
        self.assertTrue(self.w.holding)
        self.assertEqual(self.w.balls, [])
        self.assertEqual(self.w.tof_text(), "60")

    def test_a_ball_beside_the_claw_is_not_taken(self):
        self.w.balls = [[8.0, 21.0]]
        self.arm("V2 150 600", "V0 170 600")
        self.assertFalse(self.w.holding)
        self.assertEqual(len(self.w.balls), 1)

    def test_closing_with_the_arm_up_takes_nothing(self):
        self.w.balls = [[0.0, 21.0]]
        self.arm("V2 90 600", "V0 170 600")
        self.assertFalse(self.w.holding)

    def test_opening_the_jaws_drops_the_ball_at_the_claw(self):
        self.w.balls = [[0.0, 21.0]]
        self.arm("V2 150 600", "V0 170 600")
        self.arm("V2 90 60")
        self.assertTrue(self.w.holding)                                          # lifting does not let go
        self.w.command("M10 50 3")
        run(self.w, 2.0)
        self.arm("V2 140 600", "V0 0 600")
        self.assertFalse(self.w.holding)
        self.assertEqual(len(self.w.balls), 1)
        self.assertAlmostEqual(self.w.balls[0][1], 31.0)

    def test_servo_limits_and_holding_a_remembered_angle(self):
        self.arm("V1 10 600", "H2 150")
        self.assertEqual(self.w.servos[1], 80)
        self.assertEqual(self.w.servos[2], 150)


class SensorTest(unittest.TestCase):
    def setUp(self):
        self.w = SimWorld(perfect=True)

    def test_the_ultrasonic_sees_a_ball_ahead(self):
        self.assertEqual(self.w.distance_text(), "-1")
        self.w.balls = [[0.0, 44.0], [0.0, 80.0], [30.0, 30.0]]                  # the nearest one ahead counts
        self.assertEqual(self.w.distance_text(), "30.0")

    def test_with_the_arm_down_the_ultrasonic_sees_the_arm(self):
        self.w.command("H2 150")
        self.assertEqual(self.w.distance_text(), "2.5")

    def test_the_gripper_sensor(self):
        self.w.balls = [[0.0, 42.0]]
        self.assertEqual(self.w.tof_text(), "-1")                                # arm up
        self.w.command("H2 150")
        self.assertEqual(self.w.tof_text(), "200")


class ScatterInAnAreaTest(unittest.TestCase):
    def test_random_balls_land_inside_the_work_area(self):
        for seed in range(20):
            w = SimWorld(seed=seed)
            w.area = WorkArea(length=300.0, width=200.0)
            w.place_random(5)
            self.assertEqual(len(w.balls), 5, seed)
            for ball in w.balls:
                self.assertTrue(w.area.contains(ball, 10.0), ball)
                self.assertGreaterEqual(math.hypot(*ball), 35.0)


class ScatterTest(unittest.TestCase):
    def test_random_balls_keep_clear_of_each_other_the_car_and_the_goal(self):
        for seed in range(20):
            w = SimWorld(seed=seed)
            w.goal = Goal(0.0, 80.0, 20.0)
            w.place_random(5)
            self.assertEqual(len(w.balls), 5)
            for i, (x, y) in enumerate(w.balls):
                self.assertGreaterEqual(math.hypot(x, y), 35.0)
                self.assertGreater(math.hypot(x, y - 80.0), 20.0)
                self.assertLessEqual(max(abs(x), abs(y)), 120.0)
                self.assertTrue(all(math.hypot(x - a, y - b) >= 15.0 for a, b in w.balls[:i]))


if __name__ == "__main__":
    unittest.main()
