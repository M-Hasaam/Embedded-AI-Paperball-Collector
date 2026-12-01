"""The simulation's speed: its own clock runs 1x to 64x real time, in the same small steps whatever the speed."""
import json
import sys
import time
import tkinter as tk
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

    def test_a_frame_stops_when_its_real_time_is_used_up(self):
        self.clock.speed = 64
        self.real += 0.1                                                      # 213 steps are due
        taken = 0
        for _ in self.clock.steps():
            taken += 1
            self.real += 0.01                                                 # each takes a hundredth of a second to work out
        self.assertEqual(taken, round(SimClock.FRAME_BUDGET_S / 0.01))
        self.assertAlmostEqual(self.clock.monotonic(), 100.0 + taken * SimClock.STEP_S)

    def test_the_steps_a_frame_had_no_time_for_are_dropped(self):
        self.clock.speed = 64
        self.real += 0.1
        for _ in self.clock.steps():
            self.real += 0.01
        self.clock.speed = 1
        self.clock._seen = self.real
        self.assertEqual(self.pass_real(0.03), 1)                             # nothing left over to hurry through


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
        self.assertEqual([b.cget("text") for b in self.app.speed_buttons], ["1x", "2x", "4x", "8x", "16x", "32x", "64x"])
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
        for factor, button in ((1, 0), (8, 3), (64, 6)):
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

    def test_a_window_that_is_behind_takes_its_next_frame_sooner(self):
        self.with_clock()
        real_tick = self.app._sim_tick

        def slow_tick(now):
            self.real[0] += 0.01                                              # each step takes this long to work out
            real_tick(now)

        with mock.patch.object(self.app.root, "after") as after:
            self.pump()
            self.assertEqual(after.call_args.args[0], 30)
            self.app.speed_buttons[6].invoke()
            with mock.patch.object(self.app, "_sim_tick", slow_tick):
                self.pump()
            self.assertEqual(after.call_args.args[0], 5)
            self.app.speed_buttons[0].invoke()
            self.pump()
            self.assertEqual(after.call_args.args[0], 30)

    def test_cards_that_are_never_shown_are_not_drawn(self):
        app = self.app
        with mock.patch.object(app.level, "show") as level, mock.patch.object(app._tof_font, "measure") as measure, \
                mock.patch.object(app.dial, "create_line") as needle, mock.patch.object(app.dist_bar, "create_rectangle") as bar:
            self.step(1.0)
        for drawn in (level, measure, needle, bar):
            drawn.assert_not_called()
        self.assertNotEqual(app.sensor_panel.values["distance"].get(), "--")   # the column that is shown still lives

    def test_cards_that_are_never_shown_get_no_text(self):
        app = self.app
        app.sim.balls = [[0.0, 80.0]]
        app.set_goal(Goal(80.0, 80.0))
        self.assertTrue(app.collect_window.collect())
        names = ("dist_var", "dist_note", "us_var", "tof_var", "heading_var", "spin_var", "tilt_var", "accel_var",
                 "enc_dist_var", "enc_speed_var", "enc_wheels_var")
        writes = []
        for name in names:
            patch = mock.patch.object(getattr(app, name), "set", lambda value, name=name: writes.append(name))
            patch.start()
            self.addCleanup(patch.stop)
        self.step(4.0)
        self.assertEqual(sorted(set(writes)), [])
        self.assertNotEqual(app.wheel_cm, (0.0, 0.0))                         # the car drove, and the readings still arrive
        self.assertNotEqual(app.sensor_panel.values["encoders"].get(), "--")

    def test_the_collect_log_is_written_out_once_a_frame(self):
        self.with_clock()
        self.app.sim.balls = [[0.0, 80.0]]
        self.app.set_goal(Goal(80.0, 80.0))
        self.app.speed_buttons[6].invoke()
        collect = self.app.collect_window
        self.assertTrue(collect.collect())
        with mock.patch.object(collect.log_box, "delete", wraps=collect.log_box.delete) as rewritten:
            for _ in range(10):
                self.pump()
        self.assertLessEqual(rewritten.call_count, 10)
        self.assertGreater(collect.log_box.size(), 0)

    def test_a_whole_run_at_sixty_four_times_goes_as_it_does_at_one(self):
        self.with_clock()
        app, sim = self.app, self.app.sim
        goal = Goal(-90.0, 60.0, 10.0)
        app.set_goal(goal)
        sim.perfect = True
        sim.balls = [[10.0, 90.0], [50.0, 40.0]]
        app.speed_buttons[6].invoke()
        collect = app.collect_window
        collect.home_var.set(True)
        for _ in range(3):
            self.pump()
        self.assertTrue(collect.collect(), collect.status_var.get())
        pumps = 0
        while collect.active and pumps < 600:
            self.pump()
            pumps += 1
            self.assertFalse(body_inside((sim.x, sim.y, sim.h), goal, app.dims))
        self.assertEqual(collect.status_var.get(), "Done: 2 balls delivered, back at the start")
        self.assertEqual([in_goal(goal, *b) for b in sim.balls], [True, True])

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


class DelayedDriveCommandTest(DashboardTest):
    """A drive command takes a little while to reach the car over Bluetooth: it does so in the simulation too, so that what Collect
    allows for that delay is tested against something."""

    def setUp(self):
        self.build("--sim")
        self.app.sim.perfect = True
        self.step(0.3)

    def test_a_drive_starts_a_tenth_of_a_second_late(self):
        self.app._send("M40 100 1")
        self.step(0.05)
        self.assertEqual(self.app.sim.y, 0.0)
        self.step(0.3)
        self.assertGreater(self.app.sim.y, 3.0)

    def test_a_stop_sent_after_it_comes_after_it(self):
        self.app._send("M40 100 1")
        self.app._send("S")
        self.step(2.0)
        self.assertLess(self.app.sim.y, 0.5)                                 # the drive was started and stopped, in that order

    def test_other_commands_are_not_held_up(self):
        self.app._send("U")
        self.step(0.1)
        self.assertGreater(self.app.sim.y, 1.0)
        self.app._send("S")

    def test_a_running_drive_goes_on_until_the_new_one_arrives(self):
        self.app._send("M100 100 1")
        self.step(1.0)
        self.app._send("M30 50 1")                                           # sent now, there 0.1 s later: 3 cm further on
        was = self.app.sim.y
        self.step(0.07)
        self.assertGreater(self.app.sim.y - was, 1.0)
        self.step(3.0)
        self.assertAlmostEqual(self.app.sim.y - was, 33.0, delta=3.0)


class SpeedAt100KeptTest(DashboardTest):
    """The Test drive's figure is a calibration: it is written to calibration/car_speed.json and is the same after a restart."""

    def test_the_test_drive_keeps_its_figure_for_the_next_start(self):
        self.build("--sim")
        self.assertEqual(self.app.tracker.cm_per_s_100, 30.0)
        with mock.patch.object(dashboard.simpledialog, "askfloat", return_value=81.0):
            self.app._finish_test_drive(100)                                   # 81 cm in the 3 s of the drive
        self.assertAlmostEqual(self.app.tracker.cm_per_s_100, 27.0)
        self.assertEqual(json.loads((self.folder / "car_speed.json").read_text(encoding="utf-8")), {"cm_per_s_100": 27.0})
        self.app.closing = True
        again = dashboard.Dashboard(tk.Toplevel(self.win.master))
        self.addCleanup(lambda: setattr(again, "closing", True))
        self.assertAlmostEqual(again.tracker.cm_per_s_100, 27.0)

    def test_a_cancelled_test_drive_changes_nothing(self):
        self.build("--sim")
        with mock.patch.object(dashboard.simpledialog, "askfloat", return_value=None):
            self.app._finish_test_drive(100)
        self.assertFalse((self.folder / "car_speed.json").exists())

    def test_the_speed_typed_in_the_box_is_kept_too(self):
        self.build("--sim")
        self.app.path_window.speed_var.set("25.5")
        self.app.path_window.apply_speed()
        self.assertEqual(json.loads((self.folder / "car_speed.json").read_text(encoding="utf-8")), {"cm_per_s_100": 25.5})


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
