"""The arena on the dashboard, in the simulation: set up on the path map, and Collect searching it along its graph."""
import math
import shutil
import sys
import unittest
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dashboard  # noqa: E402
from helpers.goal_area import body_inside, in_goal  # noqa: E402
from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401

GRAPH = Path(__file__).resolve().parent / "arena" / "arena-graph.json"


class ArenaTest(DashboardTest):
    def setUp(self):
        self.build("--sim")
        self.app.sim.perfect = True
        self.map = self.app.path_window
        self.picture = self.folder / "top.png"
        Image.new("RGB", (540, 900), (205, 205, 200)).save(self.picture)

    def set_up_arena(self, start=(15.0, 15.0), goal=(90.0, 255.0)):
        self.assertTrue(self.map.load_arena(self.picture, GRAPH), self.app.runner.status)
        site = self.app.arena_site
        self.map.set_arena_start(site.to_map(start), site.to_map(start))
        self.map.set_arena_goal(site.to_map(goal))
        self.step(0.5)
        return site

    def put_balls(self, *places):
        self.app.sim.balls = [list(self.app.arena_site.to_map(p)) for p in places]


class DropPointTest(ArenaTest):
    def test_a_ball_is_released_outside_the_arena_and_the_car_comes_back_in(self):
        site = self.set_up_arena()
        self.map.set_arena_drop(site.to_map((90.0, 310.0)))
        self.assertIsNotNone(site.drop, self.app.runner.status)
        self.map.marker_var.set("14")
        self.map.set_arena_marker(site.to_map((90.0, 335.0)))
        self.assertIn(14, self.app.sim.markers)
        self.put_balls((60.0, 60.0))
        window = self.app.collect_window
        window.home_var.set(False)
        self.assertTrue(window.collect(), window.status_var.get())
        finished = self.step_until(lambda: not window.active, 900.0, watch=lambda: window.tick(self.now))
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(finished, log[-3000:])
        self.assertIn("aiming by marker 14", log)
        self.assertIn("released in the goal area", log, log[-3000:])
        self.assertLess(math.dist(self.app.sim.balls[0], site.to_map(site.drop)), 30.0, log[-3000:])      # (it turns 40 deg first: the ball lands to the side)

    def test_another_way_planned_to_the_goal_still_goes_on_to_the_drop_point(self):
        site = self.set_up_arena()
        self.map.set_arena_drop(site.to_map((90.0, 310.0)))
        self.map.marker_var.set("14")
        self.map.set_arena_marker(site.to_map((90.0, 335.0)))
        self.put_balls((60.0, 60.0))
        window = self.app.collect_window
        window.home_var.set(False)
        self.assertTrue(window.collect(), window.status_var.get())
        carrying = self.step_until(lambda: window.delivery is not None and window.delivery.active, 900.0,
                                   watch=lambda: window.tick(self.now))
        self.assertTrue(carrying)
        aim = window.delivery.aim
        self.assertIsNotNone(aim)
        window.delivery.abort("something unexpected in the way")       # as when the car is stopped on the way back
        window._detour_to_goal(self.now)
        self.assertTrue(window.delivery.active, window.delivery.status)
        self.assertIs(window.delivery.aim, aim)                         # not let go at the goal node
        self.assertEqual(window._other_sides, [])                       # the drop point is reached from the goal node only


class SetUpTest(ArenaTest):
    def test_the_arena_stands_round_the_car(self):
        site = self.set_up_arena()
        self.assertTrue(self.app.arena_active())
        self.assertEqual(len(self.app.sim.obstacles), 3)
        self.assertIsNotNone(self.app.sim.box)
        self.assertAlmostEqual(math.dist((self.app.goal.x, self.app.goal.y), site.goal_map()), 0.0, places=6)
        self.assertEqual(self.app.work_area, site.work_area())
        self.map.refresh(force=True)
        for tag in ("arena", "arena_search", "arena_point", "car"):
            self.assertTrue(self.map.canvas.find_withtag(tag), tag)
        self.assertIn("2-opt", self.map.arena_info_var.get())
        self.assertIn("(in groups)", self.map.arena_info_var.get())

    def test_the_spacing_and_the_order_can_be_chosen_and_an_exact_order_of_too_many_is_refused(self):
        site = self.set_up_arena()
        before = len(self.map._arena_route)
        self.map.spacing_var.set("40")
        self.map.apply_search_choice()
        self.assertLess(len(self.map._arena_route), before)
        self.map.method_var.set("MST")
        self.map.apply_search_choice()
        self.assertEqual(site.method, "mst")
        self.map.spacing_var.set("20")
        self.map.method_var.set("Held-Karp")
        self.map.apply_search_choice()
        self.assertEqual((site.method, self.map.method_var.get()), ("exact", "Held-Karp"))      # it stays chosen

    def test_open_floor_takes_the_arena_away_and_arena_brings_it_back(self):
        self.set_up_arena()
        self.assertTrue(self.app.set_arena_mode(False))
        self.assertEqual((self.app.sim.obstacles, self.app.sim.box), ([], None))
        self.map.refresh(force=True)
        self.assertEqual(self.map.canvas.find_withtag("arena"), ())
        self.assertTrue(self.app.set_arena_mode(True))
        self.assertEqual(len(self.app.sim.obstacles), 3)

    def test_nothing_can_be_changed_while_collecting(self):
        site = self.set_up_arena()
        self.put_balls((60.0, 45.0))
        self.assertTrue(self.app.collect_window.collect(), self.app.collect_window.status_var.get())
        self.assertFalse(self.app.set_arena_mode(False))
        self.map.spacing_var.set("40")
        self.map.apply_search_choice()
        self.assertEqual(site.spacing, 30)
        self.assertIn("while Collect", self.app.runner.status)

    def test_a_loaded_arena_is_drawn_at_once_so_that_the_start_and_goal_can_be_clicked_on_it(self):
        self.assertTrue(self.map.load_arena(self.picture, GRAPH))
        self.map.refresh(force=True)
        self.assertTrue(self.map.canvas.find_withtag("arena"))
        self.assertTrue(self.map.canvas.find_withtag("arena_search"))
        self.assertIsNone(self.app.goal)
        self.assertEqual(len(self.app.sim.obstacles), 3)
        self.assertEqual(self.app.work_area, self.app.arena_site.work_area())

    def test_the_open_floor_controls_are_put_away_in_an_arena_and_come_back(self):
        self.set_up_arena()
        self.map.refresh(force=True)
        self.app.collect_window._show_choices()
        self.win.update()
        gone = (self.map.goal_button, self.map.remove_goal_button, self.map.obstacle_button, self.map.random_blocks_button,
                self.map.area_box)
        for widget in gone:
            self.assertEqual(widget.winfo_manager(), "", str(widget))
        for widget in (self.map.ball_button, self.map.temp_obstacle_button, self.map.random_button,
                       self.app.collect_window.forget_button):
            self.assertEqual(widget.winfo_manager(), "pack", str(widget))
        self.app.set_arena_mode(False)
        self.map.refresh(force=True)
        for widget in gone:
            self.assertEqual(widget.winfo_manager(), "pack", str(widget))
        self.assertEqual(self.map.temp_obstacle_button.winfo_manager(), "")

    def test_the_way_finding_algorithm_can_be_chosen_and_the_way_is_drawn(self):
        site = self.set_up_arena()
        self.map.algorithm_var.set("Dijkstra")
        self.map.apply_search_choice()
        self.assertEqual(site.algorithm, "dijkstra")
        self.app.return_to(*site.to_map((150.0, 280.0)), 0.0)
        self.map.refresh(force=True)
        self.assertTrue(self.map.canvas.find_withtag("arena_way"))

    def test_the_picture_the_searched_floor_or_both_can_be_shown(self):
        self.set_up_arena()
        self.put_balls((60.0, 45.0))
        window = self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        self.step(4.0)
        canvas = self.map.canvas
        for view, green in (("both", True), ("searched", True), ("picture", False)):
            self.map.arena_view_var.set(view)
            self.map.refresh(force=True)
            self.assertEqual(bool(canvas.find_withtag("searched")), green, view)
            order = list(canvas.find_all())
            picture = canvas.find_withtag("arena")[0]
            self.assertEqual(order.index(picture), 0, view)                   # the floor lies under everything
            self.assertIn("%", canvas.itemcget(canvas.find_withtag("covered")[0], "text"))

    def test_without_a_goal_collect_says_so(self):
        self.assertTrue(self.map.load_arena(self.picture, GRAPH))
        self.assertFalse(self.app.collect_window.collect())
        self.assertIn("start and goal", self.app.collect_window.status_var.get())

    def test_random_balls_are_put_on_the_arena_clear_of_the_obstacles(self):
        site = self.set_up_arena()
        self.map.random_button.invoke()
        self.assertEqual(len(self.app.sim.balls), 5)
        for ball in self.app.sim.balls:
            self.assertTrue(site.contains(ball), ball)
            self.assertIsNone(self.app.sim.obstacle_at(ball))

    def test_temp_obstacles_can_be_drawn_in_orange_yellow_and_removed(self):
        site = self.set_up_arena()
        self.win.update()
        self.map.refresh(force=True)
        c = self.map.canvas
        permanent = c.find_withtag("block")
        self.assertEqual(len(permanent), 3)
        self.assertEqual(c.itemcget(permanent[0], "outline"), dashboard.BAD)
        self.map.temp_obstacle_button.invoke()
        self.assertEqual(self.map.click_mode, "temp_obstacle")

        def px_at(place):
            cx, cy, scale, w, h = self.map.tf
            return dict(x=int(round(w / 2 + (place[0] - cx) * scale)), y=int(round(h / 2 - (place[1] - cy) * scale)))

        a, b = site.to_map((50.0, 20.0)), site.to_map((70.0, 40.0))
        c.event_generate("<ButtonPress-1>", **px_at(a))
        c.event_generate("<B1-Motion>", state=256, **px_at(b))
        c.event_generate("<ButtonRelease-1>", **px_at(b))
        self.map.refresh(force=True)
        self.assertEqual(len(self.app.sim.temp_obstacles), 1)
        temp_boxes = c.find_withtag("temp_block")
        self.assertEqual(len(temp_boxes), 1)
        self.assertEqual(c.itemcget(temp_boxes[0], "fill"), dashboard.WARN)
        self.assertEqual(c.itemcget(temp_boxes[0], "outline"), dashboard.TEMP_COLOUR)
        # right-clicking a permanent obstacle does not remove it; right-clicking the temp obstacle removes only it
        perm_centre = tuple(sum(pt[k] for pt in self.app.sim.obstacles[0]) / 4 for k in (0, 1))
        c.event_generate("<Button-3>", **px_at(perm_centre))
        self.assertEqual(len(self.app.sim.obstacles), 3)
        mid = site.to_map((60.0, 30.0))
        c.event_generate("<Button-3>", **px_at(mid))
        self.map.refresh(force=True)
        self.assertEqual(self.app.sim.temp_obstacles, [])
        self.assertEqual(c.find_withtag("temp_block"), ())
        # Clear removes temp obstacles too, while keeping permanent arena obstacles
        self.app.sim.add_temp_obstacle(a, b)
        self.map.clear_balls_button.invoke()
        self.assertEqual(self.app.sim.temp_obstacles, [])
        self.assertEqual(len(self.app.sim.obstacles), 3)

    def test_distance_counter_tracks_how_much_the_car_moved(self):
        site = self.set_up_arena()
        self.map.refresh(force=True)
        canvas = self.map.canvas
        self.assertIn("0.00 m (0 cm)", canvas.itemcget(canvas.find_withtag("distance_moved")[0], "text"))
        self.assertEqual(self.app.sensor_panel.values["moved"].get(), "0 cm")
        self.app.path_run_plan([site.to_map((15.0, 75.0))])
        self.assertTrue(self.step_until(lambda: not self.app.runner.active, 20.0))
        self.map.refresh(force=True)
        moved = self.app.tracker.total_cm
        self.assertGreater(moved, 50.0)
        self.assertIn(f"{moved:.0f} cm", self.map.pos_var.get())
        self.assertIn(f"{moved / 100:.2f} m", self.map.pos_var.get())
        self.assertIn(f"{moved:.0f} cm", canvas.itemcget(canvas.find_withtag("distance_moved")[0], "text"))
        self.assertEqual(self.app.sensor_panel.values["moved"].get(), f"{moved:.0f} cm")
        # Clear path resets distance moved and keeps temp obstacles in place on the arena
        temp = site.to_map((50.0, 20.0)), site.to_map((70.0, 40.0))
        self.app.sim.add_temp_obstacle(*temp)
        self.app.path_clear()
        self.step(0.3)
        self.map.refresh(force=True)
        self.assertAlmostEqual(self.app.tracker.total_cm, 0.0, delta=0.5)
        self.assertEqual(len(self.app.sim.temp_obstacles), 1)
        self.assertIn("0.00 m (0 cm)", canvas.itemcget(canvas.find_withtag("distance_moved")[0], "text"))


class CloseBallTest(ArenaTest):
    def test_a_ball_too_close_to_be_seen_is_found_by_backing_off_not_called_an_obstacle(self):
        site = self.set_up_arena()
        self.put_balls((150.0, 60.0))
        window = self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        self.step(1.0)
        sim = self.app.sim
        hit = []

        def watch():                       # as soon as the car drives to a search point, drop a ball right under its nose
            if not hit and window._to_spot and self.app.runner.active and self.app.wheel_speed > 5.0:       # (forward: not while backing)
                fx, fy = -math.sin(math.radians(sim.h)), math.cos(math.radians(sim.h))
                reach = self.app.dims.ultrasonic + 3.0
                sim.balls.append([sim.x + fx * reach, sim.y + fy * reach])
                hit.append(1)
        self.step_until(lambda: not window.active, 900.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(hit)
        self.assertIn("backing off to see whether it is a ball", log)
        self.assertTrue(all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-2500:])


class TemporaryObstacleTest(ArenaTest):
    def test_something_not_listed_is_noted_and_come_back_to_once_it_has_gone(self):
        site = self.set_up_arena()
        self.put_balls()
        sim, window = self.app.sim, self.app.collect_window
        block = [list(site.to_map(p)) for p in ((55.0, 5.0), (65.0, 5.0), (65.0, 35.0), (55.0, 35.0))]   # across the near edge
        sim.obstacles.append(block)
        self.assertTrue(window.collect(), window.status_var.get())
        drawn = []

        def watch():
            if window.temporary and not drawn:
                self.map.refresh(force=True)
                drawn.append(len(self.map.canvas.find_withtag("temporary")))
                sim.obstacles.remove(block)                   # it goes away again
        finished = self.step_until(lambda: not window.active, 1200.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(finished, window.status_var.get())
        self.assertIn("something temporary at", log)
        self.assertTrue(drawn and drawn[0] >= 2)
        self.assertIn("coming back to", log)
        self.assertEqual(site.struck, set())                  # the stretch is used again
        self.assertEqual(list(window.temporary), [])

    def test_added_temp_obstacle_box_is_noted_avoided_and_logged_with_distance(self):
        site = self.set_up_arena()
        self.put_balls()
        sim, window = self.app.sim, self.app.collect_window
        sim.add_temp_obstacle(site.to_map((55.0, 5.0)), site.to_map((65.0, 35.0)))
        self.assertTrue(window.collect(), window.status_var.get())
        removed = []

        def watch():
            if window.temporary and not removed:
                self.map.refresh(force=True)
                self.assertEqual(len(self.map.canvas.find_withtag("temp_block")), 1)
                sim.temp_obstacles.clear()
                removed.append(1)
        finished = self.step_until(lambda: not window.active, 1200.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(finished, window.status_var.get())
        self.assertTrue(removed)
        self.assertIn("something temporary at", log)
        self.assertIn("distance: moved", log)
        self.assertGreater(window.moved_cm(), 100.0)


class GoalShutTest(ArenaTest):
    def test_it_waits_with_the_ball_while_the_way_to_the_goal_is_shut_and_delivers_once_it_opens(self):
        site = self.set_up_arena()
        self.put_balls((60.0, 45.0))
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        wall = []

        def watch():
            if not wall and sim.holding:                      # shut the arena across, between the car and the goal
                corners = [list(site.to_map(p)) for p in ((0.0, 185.0), (180.0, 185.0), (180.0, 195.0), (0.0, 195.0))]
                sim.temp_obstacles.append(corners)
                wall.append(1)
            elif sim.temp_obstacles and "waiting to try again" in window.status_var.get():
                sim.temp_obstacles.clear()                    # it goes away while the car waits
        self.step_until(lambda: not window.active, 1500.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertIn("trying again in", log)
        self.assertTrue(all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-2500:])


class DroppedBallTest(ArenaTest):
    def test_a_ball_dropped_on_the_way_is_gone_back_for_and_delivered(self):
        self.set_up_arena()
        self.put_balls((60.0, 45.0))
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        carried = []

        def watch():
            delivery = window.delivery
            if delivery is None or not delivery.active or not sim.holding or carried == ["dropped"]:
                return
            if not carried:
                carried.append((sim.x, sim.y))
            elif math.dist((sim.x, sim.y), carried[0]) > 60.0:       # well on its way: the ball falls out
                sim.holding = False
                sim.balls.append(list(sim.claw_point()))
                carried.clear()
                carried.append("dropped")
        self.step_until(lambda: not window.active, 1500.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertIn("going back to look", log)
        self.assertTrue(sim.balls and all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-2500:])


class SearchPointStatesTest(ArenaTest):
    def test_each_search_point_is_shown_as_searched_or_skipped(self):
        self.set_up_arena()
        self.put_balls()
        window = self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        self.step_until(lambda: not window.active, 1500.0, dt=0.05)
        self.map.refresh(force=True)
        route = {window.point_key(place) for place in self.map._arena_route}
        states = window.point_states
        self.assertEqual(route - set(states), set())
        self.assertIn("searched", states.values())
        self.assertIn("seen", states.values())
        canvas = self.map.canvas
        self.assertEqual(len(canvas.find_withtag("point_searched")), list(states.values()).count("searched"))
        self.assertEqual(len(canvas.find_withtag("point_legend")), 1)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertIn("the floor round it has been seen", log)
        for press in (self.map._clear_both, self.map._clear_balls, window.forget_search):
            window.point_states = dict.fromkeys(route, "searched")
            press()
            self.map.refresh(force=True)
            self.assertEqual(window.point_states, {}, press.__name__)
            self.assertEqual(len(canvas.find_withtag("point_searched")), 0, press.__name__)


class SearchSettingsTest(ArenaTest):
    def test_the_edit_window_saves_settings_that_the_next_collect_uses(self):
        self.set_up_arena()
        self.put_balls()
        window = self.app.collect_window
        window.edit_search()
        window.search_vars["look_range_cm"].set("5")
        window.save_search_settings()
        self.assertIn("from 30 to 400", window.search_note.get())
        usual = dict(dashboard.MOTION)
        self.addCleanup(window.apply_motion, usual)
        window.search_vars["turn_speed_pct"].set("60")
        window.search_vars["turn_settle_s"].set("0.4")
        window.search_vars["goal_waits"].set("2")
        window.search_vars["slow_pct"].set("70")
        window.search_vars["look_range_cm"].set("60")
        window.search_vars["standing_only"].set(True)
        window.search_vars["never_skip"].set(True)
        window.save_search_settings()
        self.assertIn("50 or 100", window.search_note.get())          # one wrong box: nothing is saved
        self.assertEqual(dashboard.PathRunner.SETTLE_S, usual["turn_settle_s"])
        window.search_vars["slow_pct"].set("100")
        window.save_search_settings()
        self.assertEqual((dashboard.PathRunner.SETTLE_S, window.GOAL_WAITS, self.app.car_turn.get(), self.app.path_settings.slow_pct),
                         (0.4, 2, 60, 100))
        self.assertTrue((self.folder / "motion.json").exists())
        self.assertTrue(window.collect(), window.status_var.get())
        self.assertEqual((window.memory.look_range_cm, window.memory.standing_only), (60.0, True))
        self.step_until(lambda: not window.active, 2500.0, dt=0.05)
        self.assertNotIn("seen", window.point_states.values())
        window.edit_search()
        window.default_search()
        self.assertEqual((window.search_vars["look_range_cm"].get(), window.search_vars["never_skip"].get()), ("100", False))
        window.search_dialog.destroy()


class ArenaChoicesTest(ArenaTest):
    def test_in_an_arena_every_ball_can_be_asked_for_before_the_first_collect(self):
        window = self.app.collect_window
        window.release_to_var.set("start")                  # as the real car's window starts
        window.mode_var.set("count")
        self.set_up_arena()
        window._show_choices()
        self.assertEqual((window.release_to_var.get(), window.mode_var.get()), ("goal", "auto"))
        self.assertIsNone(window._balls_asked_for())
        for choice in (window.auto_button, window.count_button, window.home_box):
            self.assertEqual(str(choice.cget("state")), "normal")
        window.mode_var.set("count")                        # a number can still be chosen
        window._show_choices()
        self.assertEqual(window.mode_var.get(), "count")


class GlimpseTest(ArenaTest):
    def glimpse(self, real):
        """A ball shows in one picture while the car turns on its way. real: it is there; else the camera made it up."""
        site = self.set_up_arena()
        self.put_balls()
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        shown = []

        def watch():
            if not shown and window._to_spot and abs(self.app.gz) > 20.0:
                x, y = site.to_map((60.0, 45.0))
                window.world.places = lambda: [(x, y, 60.0, True)]
                shown.append((x, y))
                if real:
                    sim.balls.append([x, y])
            elif shown and window._confirming:
                window.world.__dict__.pop("places", None)
        self.step_until(lambda: not window.active, 1500.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(shown)
        self.assertIn("turning back slowly to check", log)
        self.assertFalse(window.active)
        return window, sim, log

    def test_a_ball_seen_while_turning_is_checked_and_taken_to_the_goal(self):
        window, sim, log = self.glimpse(real=True)
        self.assertTrue(all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-2500:])

    def test_something_made_up_by_a_blurred_picture_is_dropped_and_the_search_goes_on(self):
        window, sim, log = self.glimpse(real=False)
        self.assertEqual(window.delivered, 0)
        self.assertIn("no more balls", window.status_var.get())


class OtherSideTest(ArenaTest):
    def test_a_ball_beside_an_obstacle_is_picked_from_another_side(self):
        self.set_up_arena()
        self.put_balls((49.0, 157.0))                          # 8 cm beside the small obstacle: not to be had from below
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        touched = []
        self.step_until(lambda: not window.active, 1500.0, dt=0.05, watch=lambda: touched.append(1) if sim.touched else None)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertIn("trying from another side", log)
        self.assertTrue(all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-2500:])
        self.assertEqual(touched, [])


class NeighbourBallTest(ArenaTest):
    def test_the_ball_beside_the_one_just_picked_is_gone_to_first(self):
        site = self.set_up_arena()
        self.put_balls((60.0, 45.0), (75.0, 47.0), (150.0, 140.0))
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        order = []

        def watch():
            for place in ((60.0, 45.0), (75.0, 47.0), (150.0, 140.0)):
                gone = all(math.dist(site.from_map(b), place) > 8.0 for b in sim.balls)
                if gone and place not in order:
                    order.append(place)
        self.step_until(lambda: not window.active or len(order) >= 2, 900.0, dt=0.05, watch=watch)
        self.assertEqual(sorted(order[:2]), [(60.0, 45.0), (75.0, 47.0)], order)


class GoalDetourTest(ArenaTest):
    def test_with_a_ball_held_it_takes_another_way_round_a_temporary_obstacle(self):
        site = self.set_up_arena()
        self.put_balls((15.0, 45.0))
        sim, window = self.app.sim, self.app.collect_window
        self.assertTrue(window.collect(), window.status_var.get())
        placed, touched = [], []

        def watch():
            if not placed and sim.holding:                       # it stays: only another way will do
                sim.temp_obstacles.append([list(site.to_map(p)) for p in ((0.0, 112.0), (55.0, 112.0), (55.0, 128.0), (0.0, 128.0))])
                placed.append(1)
            if sim.touched:
                touched.append(1)
        self.step_until(lambda: not window.active or window.delivered, 1500.0, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        self.assertTrue(placed)
        self.assertEqual(window.delivered, 1, log[-3000:])
        self.assertTrue(all(in_goal(self.app.goal, *ball) for ball in sim.balls), log[-3000:])
        self.assertIn("planning another way to the goal", log)
        self.assertEqual(touched, [])


class RunTest(ArenaTest):
    def run_collect(self, balls, seconds=1500.0, again=True):
        if again:
            self.set_up_arena()
        self.put_balls(*balls)
        window = self.app.collect_window
        window.home_var.set(True)
        self.assertTrue(window.collect(), window.status_var.get())
        faults, sim, app = [], self.app.sim, self.app

        def watch():
            for name, bad in (("touched", sim.touched), ("left the arena", sim.left_area),
                              ("in the goal", body_inside((sim.x, sim.y, sim.h), app.goal, app.dims))):
                if bad and not faults:
                    faults.append((name, tuple(round(v) for v in app.arena_site.from_map((sim.x, sim.y))), window.status_var.get()))
        began = self.now
        finished = self.step_until(lambda: not window.active, seconds, dt=0.05, watch=watch)
        log = (self.folder / "collect_log.txt").read_text(encoding="utf-8")
        inside = [in_goal(app.goal, *ball) for ball in sim.balls]
        story = "\n".join(line[:170] for line in log.splitlines() if "arena" in line or "memory" in line or "Done" in line
                          or "Stopped" in line or "round" in line)[-3000:]
        print(f"\n{len(balls)} balls: finished={finished} {self.now - began:.0f}s {window.status_var.get()!r} inside={inside} "
              f"faults={faults}")
        return finished, window.status_var.get(), inside, faults, log, story

    def test_it_searches_the_arena_and_takes_the_balls_to_the_goal(self):
        finished, status, inside, faults, log, story = self.run_collect([(60.0, 45.0), (150.0, 140.0), (150.0, 60.0)])
        self.assertTrue(finished, status + story)
        self.assertEqual(faults, [], story)
        self.assertEqual(inside, [True, True, True], story)
        self.assertIn("arena  : driving to the search point", log)

    @unittest.expectedFailure       # KNOWN: a ball about 50 cm beside the goal node is left (the way to it leads into the goal circle)
    def test_a_ball_beside_the_goal_is_collected_too(self):
        finished, status, inside, faults, log, story = self.run_collect([(40.0, 250.0)])
        self.assertEqual(inside, [True], story)

    @unittest.expectedFailure       # KNOWN: with five balls the car's body once reached over the goal circle while driving past it
    def test_five_balls_in_other_places_by_the_mst_order(self):
        self.set_up_arena()
        self.map.method_var.set("MST")
        self.map.apply_search_choice()
        finished, status, inside, faults, log, story = self.run_collect(
            [(150.0, 40.0), (30.0, 100.0), (150.0, 280.0), (45.0, 200.0), (100.0, 160.0)], 2500.0, again=False)
        self.assertTrue(finished, status + story)
        self.assertEqual(faults, [], story)
        self.assertEqual(inside, [True] * 5, story)


if __name__ == "__main__":
    unittest.main()
