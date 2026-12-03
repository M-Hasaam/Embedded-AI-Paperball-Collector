"""What Collect has searched (green on the map) and where it saw balls (blue): helpers/search_memory.py."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.car_dims import CarDims  # noqa: E402
from helpers.search_memory import CELL_CM, Ball, SearchMemory  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402

D = CarDims()                                   # camera 18 cm ahead of the car's middle, view 55 degrees


def cell_at(memory, x, y):
    return memory.cell_of(x, y) in memory.cells


class KnownObstacleTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory(cell_cm=10.0)
        self.memory.solids = [[(-8.0, 50.0), (8.0, 50.0), (8.0, 60.0), (-8.0, 60.0)]]   # a small block straight ahead

    def test_only_what_the_block_hides_stays_unsearched_when_the_sensor_reads_the_block(self):
        self.memory.look((0.0, 0.0, 0.0), D, [], sight_cm=32.0)
        self.assertFalse(cell_at(self.memory, 0.0, 95.0))                 # behind the block
        self.assertFalse(cell_at(self.memory, 0.0, 55.0))                 # under it
        self.assertTrue(cell_at(self.memory, 35.0, 95.0))                 # past it, to the side: seen
        self.assertTrue(cell_at(self.memory, 0.0, 35.0))                  # in front of it

    def test_nothing_outside_the_floor_is_marked(self):
        self.memory.floor = lambda place: place[1] < 60.0
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.assertTrue(self.memory.cells)
        self.assertTrue(all(self.memory.center(c)[1] < 60.0 for c in self.memory.cells))


class SensorSightTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory()

    def test_floor_beyond_what_the_sensor_reads_is_not_marked(self):
        self.memory.look((0.0, 0.0, 0.0), D, [], sight_cm=40.0)           # something 40 cm ahead of the camera (y = 58)
        self.assertTrue(cell_at(self.memory, 0.0, 40.0))
        self.assertFalse(cell_at(self.memory, 0.0, 90.0))
        self.assertFalse(cell_at(self.memory, 30.0, 100.0))               # the whole arc is cut, as the sensor says

    def test_no_reading_leaves_the_whole_view(self):
        self.memory.look((0.0, 0.0, 0.0), D, [], sight_cm=None)
        self.assertTrue(cell_at(self.memory, 0.0, 90.0))

    def test_a_ball_beyond_the_reading_is_not_counted_missing(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 70.0, 52.0, True)])
        for _ in range(5):
            self.memory.look((0.0, 0.0, 0.0), D, [], sight_cm=30.0)
        self.assertEqual(len(self.memory.balls), 1)


class MovingLookTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory()

    def test_a_picture_from_a_driving_car_notes_the_ball_and_marks_the_floor_beyond_the_near_part(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 82.0, True)], moving=True)
        self.assertEqual(len(self.memory.balls), 1)
        self.assertTrue(cell_at(self.memory, 0.0, 90.0))                  # 72 cm ahead of the camera
        self.assertFalse(cell_at(self.memory, 0.0, 30.0))                 # 12 cm ahead of it: not from a driving car

    def test_its_place_is_less_sure_than_from_a_standing_car(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 82.0, True)])
        still = self.memory.balls[0].spread
        other = SearchMemory()
        other.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 82.0, True)], moving=True)
        self.assertGreater(other.balls[0].spread, still)

    def test_a_ball_not_in_a_driving_picture_is_not_counted_missing(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 70.0, 52.0, True)])
        for _ in range(5):
            self.memory.look((0.0, 0.0, 0.0), D, [], moving=True)
        self.assertEqual(len(self.memory.balls), 1)


class CoverageTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory()

    def test_a_look_marks_the_wedge_in_front_of_the_camera(self):
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.assertTrue(cell_at(self.memory, 0.0, 60.0))
        self.assertTrue(cell_at(self.memory, 0.0, 110.0))                 # 18 + 100 = 118 cm ahead of the car is the farthest
        self.assertFalse(cell_at(self.memory, 0.0, 130.0))
        self.assertTrue(cell_at(self.memory, 30.0, 100.0))                # 17 degrees to the right
        self.assertFalse(cell_at(self.memory, 0.0, 150.0))
        self.assertFalse(cell_at(self.memory, 0.0, -40.0))                # behind
        self.assertFalse(cell_at(self.memory, 100.0, 40.0))               # far off to the side
        self.assertFalse(cell_at(self.memory, 100.0, 100.0))              # 45 degrees: outside the 27.5 degrees each way

    def test_the_wedge_turns_with_the_car(self):
        self.memory.look((0.0, 0.0, 90.0), D, [])                         # facing left, along -x
        self.assertTrue(cell_at(self.memory, -100.0, 0.0))
        self.assertFalse(cell_at(self.memory, 100.0, 0.0))
        self.assertFalse(cell_at(self.memory, 0.0, 100.0))

    def test_a_turn_all_the_way_round_marks_a_disc(self):
        for heading in range(0, 360, 30):
            self.memory.look((0.0, 0.0, float(heading)), D, [])
        for x, y in ((90.0, 0.0), (-90.0, 0.0), (0.0, 90.0), (0.0, -90.0), (60.0, 60.0), (-60.0, -60.0), (0.0, 20.0)):
            self.assertTrue(cell_at(self.memory, x, y), (x, y))
        self.assertFalse(cell_at(self.memory, 200.0, 0.0))

    def test_it_stays_marked(self):
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.memory.look((300.0, 300.0, 0.0), D, [])
        self.assertTrue(cell_at(self.memory, 0.0, 60.0))
        self.assertTrue(cell_at(self.memory, 300.0, 360.0))

    def test_how_much_of_an_area_is_searched(self):
        area = WorkArea(0.0, 0.0, 0.0, 600.0, 400.0)
        self.assertEqual(self.memory.coverage(area), 0.0)
        for x, y in ((a, b) for a in (-100, 0, 100) for b in (70, 220, 370, 470)):
            for heading in range(0, 360, 30):
                self.memory.look((float(x), float(y), float(heading)), D, [])
        self.assertGreater(self.memory.coverage(area), 0.9)
        self.assertEqual(self.memory.coverage(None), 0.0)

    def test_forget_clears_everything(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 80.0, 60.0, True)])
        self.memory.forget()
        self.assertEqual((self.memory.cells, self.memory.balls), (set(), []))


class BallsTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory()

    def test_a_ball_in_the_picture_is_remembered_with_how_unsure_its_place_is(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 80.0, True), (50.0, 140.0, 120.0, False)])
        sure, rough = sorted(self.memory.balls, key=lambda b: b.spread)
        self.assertAlmostEqual(sure.spread, 8.0)                           # 10% of 80 cm
        self.assertAlmostEqual(rough.spread, 24.0)                         # 20% of 120 cm
        self.assertEqual(len(self.memory.balls), 2)

    def test_it_is_never_more_sure_than_6_cm(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 30.0, 12.0, True)])
        self.assertEqual(self.memory.balls[0].spread, 6.0)

    def test_the_same_ball_seen_again_sharpens_it(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(10.0, 100.0, 80.0, True)])
        self.memory.look((0.0, 20.0, 0.0), D, [(14.0, 104.0, 60.0, True)])
        (ball,) = self.memory.balls
        self.assertEqual(ball.seen, 2)
        self.assertLess(ball.spread, 6.1)
        self.assertTrue(10.0 < ball.x < 14.0 and 100.0 < ball.y < 104.0)

    def test_a_ball_far_from_the_others_is_another_ball(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 80.0, True), (60.0, 100.0, 90.0, True)])
        self.assertEqual(len(self.memory.balls), 2)

    def test_a_ball_gone_from_a_place_looked_at_from_near_is_forgotten_after_three_pictures(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        for n in (1, 2):
            self.memory.look((0.0, 0.0, 0.0), D, [])
            self.assertEqual(len(self.memory.balls), 1, n)
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.assertEqual(self.memory.balls, [])

    def test_a_ball_seen_again_clears_the_count_of_empty_pictures(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.memory.look((0.0, 0.0, 0.0), D, [])
        self.assertEqual(len(self.memory.balls), 1)

    def test_empty_pictures_from_far_off_prove_nothing(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 130.0, 112.0, True)])
        for _ in range(5):
            self.memory.look((0.0, 0.0, 0.0), D, [])
        self.assertEqual(len(self.memory.balls), 1)                        # 112 cm from the camera: beyond the 80 cm that count

    def test_empty_pictures_that_look_elsewhere_prove_nothing(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        for _ in range(5):
            self.memory.look((0.0, 0.0, 180.0), D, [])                     # looking the other way
        self.assertEqual(len(self.memory.balls), 1)

    def test_a_ball_that_must_be_left_alone_is_forgotten(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        self.memory.look((0.0, 0.0, 180.0), D, [], hides=lambda place: place[1] > 50.0)
        self.assertEqual(self.memory.balls, [])

    def test_a_pick_lets_the_floor_round_it_count_as_not_searched(self):
        for heading in range(0, 360, 30):
            self.memory.look((0.0, 0.0, float(heading)), D, [])
        self.assertTrue(cell_at(self.memory, 50.0, 0.0))
        self.memory.picked((40.0, 0.0))
        self.assertFalse(cell_at(self.memory, 50.0, 0.0))                  # within 35 cm of the claw
        self.assertTrue(cell_at(self.memory, 100.0, 0.0))                  # farther than 35 cm from the claw: still searched
        self.assertTrue(cell_at(self.memory, -100.0, 0.0))                 # elsewhere it stays

    def test_two_balls_near_each_other_are_not_taken_for_one_when_the_camera_is_calibrated(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 120.0, 100.0, True), (45.0, 120.0, 105.0, True)])
        self.assertEqual(len(self.memory.balls), 2)

    def test_a_place_marked_as_searched_by_hand(self):
        self.memory.mark_disc(100.0, 100.0, 50.0)
        self.assertTrue(cell_at(self.memory, 100.0, 100.0))
        self.assertTrue(cell_at(self.memory, 130.0, 100.0))
        self.assertFalse(cell_at(self.memory, 200.0, 100.0))

    def test_a_pick_forgets_the_ball_at_the_claw(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 40.0, 22.0, True), (80.0, 40.0, 90.0, True)])
        gone = self.memory.picked((2.0, 38.0))
        self.assertAlmostEqual(gone.y, 40.0, delta=1.0)
        self.assertEqual(len(self.memory.balls), 1)
        self.assertIsNone(self.memory.picked((2.0, 38.0)))                 # no other ball near
        self.assertEqual(len(self.memory.balls), 1)

    def test_the_nearest_ball_to_a_place(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 80.0, True), (50.0, 40.0, 40.0, True)])
        self.assertEqual(self.memory.nearest_ball((0.0, 0.0)).y, 40.0)
        self.assertEqual(self.memory.nearest_ball((0.0, 300.0)).y, 100.0)
        self.assertIsNone(SearchMemory().nearest_ball((0.0, 0.0)))

    def test_a_dropped_ball_is_gone(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 100.0, 80.0, True)])
        self.memory.drop(self.memory.balls[0])
        self.assertEqual(self.memory.balls, [])


class WhereNextTest(unittest.TestCase):
    def setUp(self):
        self.memory = SearchMemory()
        self.area = WorkArea(0.0, 0.0, 0.0, 600.0, 400.0)

    def test_the_view_spot_is_70_cm_from_the_ball_on_the_car_s_side_facing_a_little_to_one_side(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 200.0, 182.0, True)])
        ball = self.memory.balls[0]
        x, y, heading = self.memory.view_spot(ball, (0.0, 0.0))
        self.assertAlmostEqual(math.dist((x, y), (ball.x, ball.y)), 70.0, delta=0.5)
        self.assertAlmostEqual(x, 0.0, delta=0.5)
        self.assertAlmostEqual(y, 130.0, delta=0.5)
        self.assertAlmostEqual(heading, -20.0)                              # straight at it is heading 0: 20 degrees to the right

    def test_a_car_already_near_stays_and_turns_toward_it(self):
        self.memory.look((0.0, 0.0, 0.0), D, [(0.0, 60.0, 42.0, True)])
        ball = self.memory.balls[0]
        x, y, heading = self.memory.view_spot(ball, (0.0, 20.0))
        self.assertEqual((x, y), (0.0, 20.0))
        self.assertAlmostEqual(heading, -20.0)

    def test_an_empty_area_has_a_place_to_search_from(self):
        spot = self.memory.next_spot(self.area, D, (0.0, 0.0))
        self.assertIsNotNone(spot)
        self.assertTrue(self.area.contains(spot[:2]))

    def test_it_goes_to_what_is_not_searched_and_prefers_what_is_near(self):
        for heading in range(0, 360, 30):
            self.memory.look((0.0, 70.0, float(heading)), D, [])
        near = self.memory.next_spot(self.area, D, (0.0, 70.0))
        far_first = SearchMemory().next_spot(self.area, D, (0.0, 70.0))
        self.assertGreater(math.dist(near[:2], (0.0, 70.0)), 40.0)          # not the place it just searched
        self.assertIsNotNone(far_first)

    def test_nothing_is_left_when_the_whole_area_has_been_searched(self):
        for along in range(30, 640, 60):
            for across in range(-200, 201, 60):
                x, y = self.area.to_map(float(along), float(across))
                for heading in range(0, 360, 30):
                    self.memory.look((x, y, float(heading)), D, [])
        self.assertGreater(self.memory.coverage(self.area), 0.97)
        self.assertIsNone(self.memory.next_spot(self.area, D, (0.0, 0.0)))

    def test_a_place_the_car_may_not_stand_at_is_skipped(self):
        refused = []

        def valid(place):
            refused.append(place)
            return None
        self.assertIsNone(self.memory.next_spot(self.area, D, (0.0, 0.0), valid=valid))
        self.assertTrue(refused)

    def test_without_a_work_area_there_is_nowhere_to_search(self):
        self.assertIsNone(self.memory.next_spot(None, D, (0.0, 0.0)))


class TwoBallsTest(unittest.TestCase):
    def test_two_balls_in_one_picture_are_remembered_as_two_however_close(self):
        memory, dims = SearchMemory(), CarDims()
        both = [(0.0, 60.0, 60.0, False), (8.0, 62.0, 62.0, False)]
        for _ in range(3):
            memory.look((0.0, 0.0, 0.0), dims, both)
        self.assertEqual(len(memory.balls), 2, memory.balls)
        self.assertEqual([ball.seen for ball in memory.balls], [3, 3])


class PickedWithAnotherInViewTest(unittest.TestCase):
    def test_the_circle_of_the_ball_still_in_view_is_kept_and_put_where_it_is_seen(self):
        memory = SearchMemory()
        memory.balls = [Ball(0.0, 42.0, 12.0), Ball(14.0, 52.0, 12.0)]      # rough: the first is really the one still lying
        memory.picked((0.0, 40.0), still_there=[(9.0, 46.0)])
        self.assertEqual([ball.place for ball in memory.balls], [(9.0, 46.0)], memory.balls)

    def test_a_ball_in_view_that_had_no_circle_gets_one_and_the_picked_one_goes(self):
        memory = SearchMemory()
        memory.balls = [Ball(1.0, 41.0, 12.0)]
        memory.picked((0.0, 40.0), still_there=[(30.0, 60.0)])
        self.assertEqual([ball.place for ball in memory.balls], [(30.0, 60.0)], memory.balls)


class UnlistedThingTest(unittest.TestCase):
    FAR = [(200.0, 200.0), (220.0, 200.0), (220.0, 220.0), (200.0, 220.0)]       # a listed obstacle well out of the way

    def furthest(self, sight_cm, solids):
        memory = SearchMemory()
        memory.solids = [solids]
        memory.look((0.0, 0.0, 0.0), D, [], sight_cm=sight_cm)
        return max(memory.center(cell)[1] for cell in memory.cells)

    def test_floor_behind_something_not_listed_is_not_marked_as_searched(self):
        self.assertLessEqual(self.furthest(30.0, self.FAR), D.camera + 30.0 + CELL_CM / 2)

    def test_a_reading_of_a_listed_obstacle_leaves_the_floor_beside_it_to_be_seen(self):
        listed = [(-5.0, 48.0), (5.0, 48.0), (5.0, 58.0), (-5.0, 58.0)]           # straight ahead, 30 from the camera
        self.assertGreater(self.furthest(30.0, listed), D.camera + 60.0)


if __name__ == "__main__":
    unittest.main()
