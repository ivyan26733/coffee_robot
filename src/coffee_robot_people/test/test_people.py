"""Tests of the tracker and the speed rule, without a camera or a robot."""
import numpy as np

from coffee_robot_people.detector import locate
from coffee_robot_people.speed import allowed_speed, describe
from coffee_robot_people.tracker import Tracker

RULE = {'top_speed': 0.45, 'near_speed': 0.15, 'near': 1.2, 'far': 3.5, 'look_ahead': 2.0}


def walk(tracker, start, velocity, seconds, seed=0, hidden=()):
    noise = np.random.default_rng(seed)
    for step in range(int(seconds * 4)):
        now = step / 4
        place = np.add(start, np.multiply(velocity, now)) + noise.normal(0, 0.05, 2)
        people = tracker.update([] if step in hidden else [place], now)
    return people


def test_tracker_measures_walking_speed():
    person, = walk(Tracker(), (5, 0), (-1.0, 0.3), 3)
    assert np.allclose(person.velocity, (-1.0, 0.3), atol=0.2)


def test_standing_person_does_not_move():
    person, = walk(Tracker(), (2, 0), (0, 0), 4)
    assert np.hypot(*person.velocity) < 0.2


def test_short_gap_keeps_the_same_person():
    person, = walk(Tracker(), (5, 0), (-1, 0), 3, hidden=(5, 6, 7))
    assert person.number == 1


def test_one_wrong_detection_is_ignored():
    tracker = Tracker()
    assert tracker.update([(2, 0)], 0) == []
    assert tracker.update([], 0.25) == []
    assert tracker.update([], 2) == [] and tracker.people == []


def test_remembers_somebody_beside_the_robot():
    tracker = Tracker()
    tracker.update([(1, 0.6)], 0)
    tracker.update([(1, 0.6)], 0.25)
    assert len(tracker.update([], 3, in_view=lambda p: False)) == 1
    assert len(tracker.update([], 3.25, in_view=lambda p: True)) == 0


def test_two_people_passing_stay_two():
    tracker = Tracker()
    for step in range(16):
        now = step / 4
        people = tracker.update([(now, 0.6), (4 - now, -0.6)], now)
    assert sorted(p.number for p in people) == [1, 2]
    assert people[0].velocity[0] > 0.7 and people[1].velocity[0] < -0.7


def test_speed_rule():
    def speed(*person):
        return allowed_speed([person], RULE)[0]
    assert allowed_speed([], RULE) == (0.45, None)
    assert speed((6, 0), (0, 0)) == 0.45
    assert speed((1, 0), (0, 0)) == 0.15
    # Same distance: coming closer is slower than standing, walking away is not slower
    assert speed((3, 0), (-1, 0)) < speed((3, 0), (0, 0)) <= speed((3, 0), (1, 0))
    assert speed((2.5, 2), (0, -1)) < speed((2.5, 2), (0, 1))  # crossing in front of us
    assert speed((-1, 0), (0, 0)) == 0.45                      # behind us


def test_describe():
    assert describe(np.array([3, 0]), np.array([-1, 0])) == 'coming closer'
    assert describe(np.array([3, 0]), np.array([1, 0])) == 'walking away'
    assert describe(np.array([3, 0]), np.array([0, 1])) == 'crossing'


def test_distance_ignores_the_wall_behind():
    depth = np.full((480, 640), 5.0, np.float32)
    depth[100:400, 290:350] = 2.0                    # a person in front of a wall
    x, _, forward = locate((280, 100, 360, 400), depth, 343, 343, 320, 240, 7)
    assert forward == 2.0 and abs(x) < 0.05
    assert locate((280, 100, 360, 400), np.full((480, 640), np.inf), 343, 343, 320, 240, 7) is None
