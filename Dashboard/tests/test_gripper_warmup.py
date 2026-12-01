import sys
import tkinter as tk
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import dashboard  # noqa: E402
from helpers.gripper_warmup import GripperWarmup  # noqa: E402


class Gripper:
    def __init__(self):
        self.at, self.deg_s, self.is_connected, self.moves = 90, 90, True, []
        self.now = 0.0

    def angle(self):
        return self.at

    def speed(self):
        return self.deg_s

    def move(self, angle):
        self.moves.append((round(self.now, 1), angle))
        self.at = angle

    def connected(self):
        return self.is_connected


class WarmupTest(unittest.TestCase):
    def setUp(self):
        self.gripper = Gripper()
        self.warmup = GripperWarmup(self.gripper, closed=180, opened=0)

    def advance(self, seconds):
        for _ in range(int(round(seconds * 10))):
            self.gripper.now += 0.1
            self.warmup.tick(self.gripper.now)

    def angles(self):
        return [a for _, a in self.gripper.moves]

    def test_it_closes_waits_opens_waits_and_closes(self):
        self.assertTrue(self.warmup.start(0.0, wait=1.0, times=1))
        self.advance(20)
        # 90 -> 180 takes 1 s, then 1 s wait; each full swing takes 2 s, then 1 s wait
        self.assertEqual(self.gripper.moves, [(0.0, 180), (2.0, 0), (5.0, 180)])
        self.assertFalse(self.warmup.active)

    def test_the_wait_that_is_chosen_is_the_pause_between_moves(self):
        self.warmup.start(0.0, wait=3.0, times=1)
        self.advance(20)
        self.assertEqual([t for t, _ in self.gripper.moves], [0.0, 4.0, 9.0])

    def test_it_does_it_the_number_of_times_asked_and_ends_closed(self):
        self.warmup.start(0.0, wait=0.0, times=3)
        self.advance(40)
        self.assertEqual(self.angles(), [180, 0, 180, 0, 180, 0, 180])
        self.assertFalse(self.warmup.active)
        self.assertIn("3", self.warmup.status)

    def test_zero_times_goes_on_until_it_is_stopped(self):
        self.warmup.start(0.0, wait=0.0, times=0)
        self.advance(60)
        self.assertTrue(self.warmup.active)
        self.assertGreater(len(self.gripper.moves), 20)
        self.warmup.stop("stopped by you")
        count = len(self.gripper.moves)
        self.advance(10)
        self.assertEqual(len(self.gripper.moves), count)              # nothing more is sent
        self.assertFalse(self.warmup.active)

    def test_it_counts_the_rounds_done(self):
        self.warmup.start(0.0, wait=0.0, times=0)
        self.assertEqual(self.warmup.rounds, 0)
        self.advance(1.0 + 2.0 + 0.2)                                 # closed, opened, closing again
        self.assertEqual(self.warmup.rounds, 1)

    def test_a_lost_connection_stops_it(self):
        self.warmup.start(0.0, wait=0.0, times=0)
        self.gripper.is_connected = False
        self.advance(1.0)
        self.assertFalse(self.warmup.active)

    def test_it_does_not_start_without_the_car_or_twice(self):
        self.gripper.is_connected = False
        self.assertFalse(self.warmup.start(0.0, 1.0, 0))
        self.gripper.is_connected = True
        self.assertTrue(self.warmup.start(0.0, 1.0, 0))
        self.assertFalse(self.warmup.start(0.0, 1.0, 0))
        self.assertEqual(len(self.gripper.moves), 1)


class DashboardWarmupTest(unittest.TestCase):
    """The button and its two boxes, on the real window code with the car faked."""

    @classmethod
    def setUpClass(cls):
        try:
            cls.root = tk.Tk()
        except tk.TclError as e:
            raise unittest.SkipTest(f"no display for Tk: {e}")
        cls.root.withdraw()

    @classmethod
    def tearDownClass(cls):
        cls.root.destroy()

    def app(self, connected=True, collecting=False, playing=False):
        sent = []
        scale = types.SimpleNamespace(value=90, get=lambda: scale.value, cget=lambda key: {"from": 0, "to": 180}[key],
                                      set=lambda v: setattr(scale, "value", v))
        speed = types.SimpleNamespace(get=lambda: 120, set=lambda v: None)
        app = types.SimpleNamespace(
            servo_scales=[scale], speed_scales=[speed], connected=types.SimpleNamespace(is_set=lambda: connected),
            warmup_wait_var=tk.StringVar(master=self.root, value="1"), warmup_times_var=tk.StringVar(master=self.root, value="0"),
            warmup_button=tk.Button(self.root, text="Warm-up"), _applying_servo=False, servo_commanded={0}, last_angles={},
            collect_window=types.SimpleNamespace(active=collecting) if collecting else None,
            moves_window=types.SimpleNamespace(player=types.SimpleNamespace(active=True)) if playing else None,
            _send=sent.append, _schedule_servo_memory_save=lambda: None)
        app.send_servo_command = lambda i, a, s: dashboard.Dashboard.send_servo_command(app, i, a, s)
        app.warmup = GripperWarmup(dashboard.DashboardGripper(app), dashboard.SERVO_CLOSED_ANGLES[0], dashboard.SERVO_OPEN_ANGLES[0])
        return app, sent

    def press(self, app):
        dashboard.Dashboard._toggle_warmup(app)

    def test_pressing_starts_it_and_pressing_again_stops_it(self):
        app, sent = self.app()
        self.press(app)
        self.assertTrue(app.warmup.active)
        self.assertEqual(sent, ["V0 180 120"])                        # closes first, at the gripper's speed slider
        self.assertIn("Stop", app.warmup_button.cget("text"))
        self.press(app)
        self.assertFalse(app.warmup.active)
        self.assertEqual(app.warmup_button.cget("text"), "Warm-up")

    def test_the_boxes_set_the_wait_and_the_times(self):
        app, _ = self.app()
        app.warmup_wait_var.set("2,5")
        app.warmup_times_var.set("4")
        self.press(app)
        self.assertEqual((app.warmup.wait, app.warmup.times), (2.5, 4))

    def test_nonsense_in_a_box_starts_nothing(self):
        for wait, times in (("x", "0"), ("-1", "0"), ("1", "2.5"), ("1", "-3"), ("61", "0")):
            app, sent = self.app()
            app.warmup_wait_var.set(wait)
            app.warmup_times_var.set(times)
            self.press(app)
            self.assertEqual((app.warmup.active, sent), (False, []), (wait, times))
            self.assertEqual((app.warmup_wait_var.get(), app.warmup_times_var.get()), ("1", "0"))      # back to what works

    def test_it_does_not_start_while_collect_or_a_move_runs(self):
        for kw in (dict(collecting=True), dict(playing=True), dict(connected=False)):
            app, sent = self.app(**kw)
            self.press(app)
            self.assertEqual((app.warmup.active, sent), (False, []), kw)

    def test_moving_the_gripper_another_way_stops_it(self):
        app, sent = self.app()
        self.press(app)
        app.send_servo_command(0, 40, 60)                             # the slider, a pose button, a move ...
        self.assertFalse(app.warmup.active)
        self.assertEqual(app.warmup_button.cget("text"), "Warm-up")
        self.assertEqual(sent[-1], "V0 40 60")

    def test_other_servos_and_a_new_gripper_speed_leave_it_running(self):
        app, _ = self.app()
        app.servo_scales.append(app.servo_scales[0].__class__(value=0, get=lambda: 0, set=lambda v: None))
        app.speed_scales.append(app.speed_scales[0])
        app.servo_commanded.add(1)
        self.press(app)
        app.send_servo_command(1, 120, 60)
        app.send_servo_command(0, 180, 300)                           # the same target at another speed
        self.assertTrue(app.warmup.active)

    def test_the_tick_shows_the_rounds_and_stops_for_collect(self):
        app, _ = self.app()
        self.press(app)
        dashboard.Dashboard._warmup_tick(app, 10_000_000.0)
        dashboard.Dashboard._warmup_tick(app, 20_000_000.0)
        self.assertIn("1", app.warmup_button.cget("text"))
        app.collect_window = types.SimpleNamespace(active=True)
        dashboard.Dashboard._warmup_tick(app, 30_000_000.0)
        self.assertFalse(app.warmup.active)


if __name__ == "__main__":
    unittest.main()
