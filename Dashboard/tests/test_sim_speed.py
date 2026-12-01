"""The simulation's speed: its own clock runs 1x to 8x real time, in the same small steps whatever the speed."""
import sys
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.goal_area import Goal, body_inside, in_goal  # noqa: E402
from helpers.sim_clock import SimClock  # noqa: E402
from sim_support import PUMP, DashboardTest, tearDownModule  # noqa: E402,F401


class ClockTest(unittest.TestCase):
    def setUp(self):
        self.real = 100.0
        self.clock = SimClock(lambda: self.real)

    def pass_real(self, seconds):
        """Let this much real time pass; the number of steps the clock hands out for it."""
        self.real += seconds
        seen = []
        for _ in self.clock.steps():
            seen.append(self.clock.monotonic())
        for a, b in zip(seen, seen[1:]):
            self.assertAlmostEqual(b - a, SimClock.STEP_S)                    # one small step at a time
        return len(seen)

    def test_it_starts_at_real_time_and_one_times(self):
        self.assertEqual((self.clock.speed, self.clock.monotonic()), (1, 100.0))

    def test_at_one_times_it_keeps_pace_with_real_time(self):
        self.assertEqual(sum(self.pass_real(0.031) for _ in range(100)), 103)    # 3.1 s
        self.assertAlmostEqual(self.clock.monotonic(), 103.09)

    def test_at_eight_times_it_takes_eight_times_as_many_steps(self):
        self.clock.speed = 8
        self.assertEqual(self.pass_real(0.06), 16)
        self.assertAlmostEqual(self.clock.monotonic(), 100.48)

    def test_the_parts_of_a_step_add_up(self):
        self.assertEqual([self.pass_real(0.02), self.pass_real(0.02)], [0, 1])

    def test_a_stall_is_not_made_up_for(self):
        self.clock.speed = 4
        self.assertLessEqual(self.pass_real(5.0), 14)                         # at most a tenth of a second's worth


class SpeedInTheWindowTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.app = self.app
        self.step(0.3)

    def with_clock(self):
        self.real = [0.0]
        clock = SimClock(lambda: self.real[0])
        clock.time = self.now
        patch = mock.patch("time.monotonic", clock.monotonic)
        patch.start()
        self.addCleanup(patch.stop)
        self.app.clock = clock
        return clock

    def pump(self, real_seconds=0.03):
        self.real[0] += real_seconds
        PUMP(self.app)

    def test_one_times_is_chosen_at_the_start_and_the_choices_are_shown(self):
        self.assertEqual(self.app.sim_speed_var.get(), 1)
        self.assertEqual([b.cget("text") for b in self.app.speed_buttons], ["1x", "2x", "4x", "8x"])
        self.win.geometry("1130x740+3000+3000")
        self.win.update()
        for button in self.app.speed_buttons:
            self.assertTrue(button.winfo_ismapped())

    def test_choosing_a_speed_sets_the_clock(self):
        clock = self.with_clock()
        self.app.speed_buttons[2].invoke()
        self.assertEqual(clock.speed, 4)
        self.app.speed_buttons[0].invoke()
        self.assertEqual(clock.speed, 1)

    def test_the_car_moves_that_much_faster(self):
        self.with_clock()
        self.app._send("U")
        for factor, button in ((1, 0), (8, 3)):
            self.app.speed_buttons[button].invoke()
            was = self.app.sim.y
            for _ in range(20):
                self.pump()
            self.assertAlmostEqual(self.app.sim.y - was, 0.6 * factor * 30.0 * self.app.sim.speed_pct / 100.0, delta=2.0 * factor)

    def test_collect_runs_without_a_loop_of_its_own(self):
        self.app.sim.balls = [[0.0, 80.0]]
        self.app.set_goal(Goal(80.0, 80.0))
        collect = self.app.collect_window
        self.assertTrue(collect.collect())
        self.step(3.0)                                                        # only the dashboard's own tick
        self.assertGreater(len(collect.approach.log), 0)

    def test_a_whole_run_at_eight_times_goes_as_it_does_at_one(self):
        self.with_clock()
        app, sim = self.app, self.app.sim
        goal = Goal(-90.0, 60.0, 10.0)
        app.set_goal(goal)
        sim.perfect = True
        sim.balls = [[10.0, 90.0], [50.0, 40.0]]
        app.speed_buttons[3].invoke()
        collect = app.collect_window
        collect.home_var.set(True)
        for _ in range(10):
            self.pump()
        self.assertTrue(collect.collect(), collect.status_var.get())
        pumps = 0
        while collect.active and pumps < 4000:
            self.pump()
            pumps += 1
            self.assertFalse(body_inside((sim.x, sim.y, sim.h), goal, app.dims))
        self.assertEqual(collect.status_var.get(), "Done: 2 balls delivered, back at the start")
        self.assertEqual([in_goal(goal, *b) for b in sim.balls], [True, True])


class SimulationProgramTest(unittest.TestCase):
    def run_main(self, *flags):
        real = time.monotonic
        made = []
        with mock.patch.object(sys, "argv", ["dashboard.py", *flags]), mock.patch.object(dashboard.tk, "Tk"), \
                mock.patch.object(dashboard.signal, "signal"), mock.patch("time.monotonic", real), \
                mock.patch.object(dashboard, "Dashboard", lambda root, clock=None: made.append((clock, time.monotonic))):
            dashboard.main()
        return made[0], real

    def test_the_simulation_gets_its_own_clock(self):
        (clock, used), _ = self.run_main("--sim")
        self.assertIsInstance(clock, SimClock)
        self.assertEqual(used, clock.monotonic)

    def test_the_real_dashboard_keeps_real_time(self):
        (clock, used), real = self.run_main()
        self.assertIsNone(clock)
        self.assertIs(used, real)


if __name__ == "__main__":
    unittest.main()
