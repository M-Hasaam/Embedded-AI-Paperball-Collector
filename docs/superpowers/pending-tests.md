# Pending tests: simulation, goal area, work area and obstacles

**Done on 2026-12-02** (branch `search-memory`). All 13 tests were written. 12 failed first, so those issues were real, and are
fixed; test 3 passed at once (Clear path does stop a drive to a search spot) and stays as a guard. Full run afterwards: 1000
tests pass (about 6 minutes), and random layouts run safely (`RandomLayoutTest`).

One more finding, not fixed (same with the memory off): a block beside the straight way back to the goal area is not in the
front sensor's beam, so the car can clip its corner while it brings a ball (random layout, seed 11). The car would need to
remember or see blocks sideways to avoid it.

The text below is the original list, kept for the reasons behind each test.

Run one test file from the repository root:

```
py -3.12 -m unittest discover -s Dashboard/tests -p test_collect_window.py
```

## Summary

| # | Issue | Test file | Rough time |
|---|---|---|---|
| 1 | First turn can swing the car farther out when it starts past the edge margin | `test_collect_window.py` | 8 min |
| 2 | Work area changed during a run is not re-checked | `test_sim_dashboard.py` | 5 min |
| 3 | No test for **Clear path** during a drive to a search spot | `test_sim_dashboard.py` | 3 min |
| 4 | A pick move ending behind its start is not checked against the edge | `test_goal_release.py` | 5 min |
| 5 | The pick-move check ignores turn steps | `test_goal_release.py` | 5 min |
| 6 | Messages say "beside the goal" for balls the work area blocks | `test_collect_window.py` | 3 min |
| 7 | Search spot count includes spots only marked as seen | `test_collect_window.py` | 3 min |
| 8 | Path points outside the area are moved without saying so | `test_sim_dashboard.py` | 5 min |
| 9 | A sideways car too close to the goal circle is treated as clear | `test_goal_release.py` | 8 min |
| 10 | A moved **Return** corner is never removed | `test_goal_release.py` | 5 min |
| 11 | Delivered count is lost from the status when a run stops with an error | `test_collect_window.py` | 3 min |
| 12 | The drive round a ball can use an old picture | `test_collect_window.py` | 5 min |
| 13 | A ball dropped well outside the circle is collected again, without end | `test_collect_window.py` | 8 min |

Suggested order: **13, 9, 1, 4** (the car can loop or cross a boundary), then 2 and 3, then the rest.

Test names below are suggestions. Test classes named in each item already exist unless marked new.

## 1. First turn past the edge margin

- **Problem:** Collect starts with a search turn wherever the car stands. If it was driven past the margin by hand, a corner
  can swing farther out.
- **Test:** `WorkAreaCollectTest.test_starting_past_the_margin_it_drives_back_in_before_it_turns`
  - Set `self.area()`, `self.pose(190.0, 100.0, 0.0)`, no ball, press Collect, run 5 s with fresh readings.
  - Expect the first movement to be a drive toward `app.work_area.clamp(...)`, with no `start_turn` before it.
- **Fix:** in `CollectWindow.collect`, if `work_area.body_inside(pose, dims)` is false, drive to the clamped place first.

## 2. Area changed during a run

- **Problem:** `_area_problem` runs only when Collect starts. Resizing or re-ticking the area mid-run is not checked, and the
  visited search spots then refer to a different grid.
- **Test:** `WorkAreaOnTheMapTest.test_the_area_cannot_be_changed_while_collecting`
  - Start Collect, then change the size boxes and call `map.apply_area()`.
  - Expect `app.work_area` unchanged, the boxes put back, and a message.
- **Fix:** in `PathWindow.apply_area`, refuse while `app.collect_window.active`.

## 3. Clear path during a drive to a search spot

- **Problem:** the behaviour is expected to work, but nothing tests it.
- **Test:** new test on a `DashboardTest` with `default_area=True`
  - Start Collect with no balls, `step_until(lambda: window._to_spot, 120)`, then `app.path_clear()` and step 5 s.
  - Expect `window.active` and `app.runner.active` both false, and the car not moving.
- **Fix:** probably none.

## 4. Pick move with a net backward drive

- **Problem:** `GoalGuardPlayer` checks only how far forward a move goes (`forward_cm`).
- **Test:** `Guards.test_a_move_that_backs_over_the_edge_is_not_played`
  - Fence with a `WorkArea`, car a few cm inside the near margin, move `drive_step(-20)`.
  - Expect `start` to return false and the player not started.
- **Fix:** add `backward_cm(move)` in `helpers/moves.py` and check it the same way.
- The recorded `pick` move (+10, then -10) is not affected.

## 5. Pick move with turn steps

- **Problem:** drive steps after a turn are judged along the starting direction.
- **Test:** `Guards.test_a_drive_after_a_turn_is_judged_the_way_the_car_then_faces`
  - Car beside the goal facing along it, move `turn_step(-90)` then `drive_step(20)` toward the circle.
  - Expect the move refused.
- **Fix:** walk the move's steps with a simulated pose and check each drive.

## 6. Wording for unreachable balls

- **Problem:** with no goal involved, the status still says "left beside the goal" or "cannot get to the balls beside the goal
  area".
- **Test:** extend `WorkAreaCollectTest.test_a_ball_the_car_cannot_reach...` to finish the run.
  - Expect the final status to say "could not be reached" and not to mention the goal.
- **Fix:** `CollectWindow._no_more_balls` and the `MAX_BLOCKS` message.

## 7. Search spot count

- **Problem:** the first drive reads "search spot 2 of 12", because the spot just looked round from is counted.
- **Test:** `SearchSpotTest`: after the first look round, decide the wording wanted and assert it.
- **Fix:** count only the spots driven to, in `_next_spot` and `_current_status`.

## 8. Path points outside the area

- **Problem:** `Run path` moves such points inside without saying so, and the map still draws them outside.
- **Test:** `WorkAreaOnTheMapTest.test_a_point_outside_the_area_is_shown_where_it_will_be_driven`
  - Add a waypoint outside, press `map.run_button`.
  - Expect the waypoint moved inside on the map, or a message in `map.status_var`.
- **Fix:** in `PathWindow._run_plan`, replace waypoints with `app.fence().clamp(...)` and report it.

## 9. Sideways car too close to the circle

- **Problem:** `CollectWindow._way_out` returns 0 ("clear") when the car faces sideways, even more than 2 cm inside the
  keep-out. Turning there can swing the rear into the circle.
- **Test:** `Guards.test_sideways_and_too_close_is_not_called_clear`
  - `CollectWindow._way_out((0.0, 65.0, 90.0), Goal(0, 100, 20), CarDims())` must not return `0.0`.
- **Fix:** return `None` there; `Delivery` already keeps the ball and stops on `None`. Check `_deliver`'s `back_first_cm`.

## 10. Return corner moved away from the goal

- **Problem:** a recorded corner inside the keep-out is moved out and listed in `runner.via`, so it is never removed. A stopped
  and restarted Return keeps it.
- **Test:** `DashboardKeepsOutTest.test_a_corner_moved_out_of_the_goal_area_is_still_forgotten`
  - Corners `[(0, 0), (0, 105), (0, 180)]`, goal at `(0, 100)`, run `path_return`, finish the leg to the moved corner.
  - Expect `len(tracker.corners)` to drop by one.
- **Fix:** in `Dashboard.path_return`, put only added way-round points in `via`, not moved corners.

## 11. Delivered count lost

- **Problem:** after one delivery, a later "missed 5 times" or "took too long" shows without the count.
- **Test:** `HowManyAndComingBackTest.test_an_error_after_a_delivery_still_says_how_many`
  - Deliver one ball, end the next approach with that reason.
  - Expect "1 ball delivered" in the status.
- **Fix:** in `CollectWindow._after_approach`, set `_final` with the count for any ending.

## 12. Old picture for the drive round

- **Problem:** `_note_block` may place the ball from `approach._last_ball`, a picture taken before the car turned.
- **Test:** `GoalAreaTest.test_a_picture_from_before_the_last_move_places_no_ball`
  - No steady ball, `_last_ball` stamped before the last motion, then call `_note_block()`.
  - Expect `_blocked_ball` to be `None`.
- **Fix:** use `_last_ball` only if taken since the car last stood still.

## 13. Endless re-collecting

- **Problem:** if a ball lands more than 8 cm outside the circle (for example a claw length under about 11 cm), it is seen,
  collected and dropped again with no limit.
- **Test:** `HowManyAndComingBackTest.test_a_ball_just_released_is_not_collected_again`
  - Goal release in Auto, then show a ball at the place the claw released it, outside the margin.
  - Expect it ignored, and the run to end with "no more balls".
- **Fix:** after a goal release, add the claw's place to `world.skipped`.

## Not tested at all yet

- Random layouts with the work area and obstacles: how often balls are delivered, and whether the car ever touches an obstacle,
  leaves the area or enters the circle. Only three fixed obstacle runs exist (`test_sim_obstacle_runs.py`).
- No independent review of the obstacle stage.
- Nothing has been tried on the real car: the sensor's narrow view, gyro and encoder drift over a 6 m area, camera distances
  near the boundaries.

## Known limits (by design, not bugs)

- **Run path** stops at an obstacle; only **Collect** steps round.
- A blocked goal is tried from two other sides only.
- Manual driving is not limited by the goal area, the work area or red lines.
