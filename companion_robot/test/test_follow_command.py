"""The rules that the follow node drives by."""
import math

from companion_robot.common import turn_points
from companion_robot.follow_node import (
    find_way, follow_command, MAX_ANGULAR, MAX_BACK, MAX_LINEAR, photo_command, Trail,
    trail_command, way_is_clear)
import numpy as np
import pytest

NOTHING = np.empty((0, 2))


def box(x, y, size):
    """Return the points that a LiDAR would see of a square box."""
    side = np.linspace(-size / 2, size / 2, 9)
    edge = np.full(9, size / 2)
    points = np.concatenate([np.stack(pair, 1) for pair in (
        (side, edge), (side, -edge), (edge, side), (-edge, side))])
    return points + [x, y]


def test_owner_ahead_and_slightly_left():
    linear, angular = follow_command(3.0, 0.3)
    assert linear == pytest.approx(0.3)
    assert angular == pytest.approx(0.12, abs=0.005)


def test_stops_at_target_distance():
    assert follow_command(1.5, 0.0) == (0.0, 0.0)


def test_never_reverses_when_owner_is_close():
    linear, _ = follow_command(0.5, 0.0)
    assert linear == 0.0


def test_turns_before_driving():
    linear, angular = follow_command(0.0, 3.0)
    assert linear == 0.0
    assert angular == MAX_ANGULAR


def test_turns_right_when_owner_is_right():
    _, angular = follow_command(3.0, -0.3)
    assert angular < 0.0


def test_speed_limits():
    for degrees in range(-180, 181, 10):
        angle = math.radians(degrees)
        for linear, angular in (
                follow_command(10 * math.cos(angle), 10 * math.sin(angle)),
                trail_command(10.0, angle)):
            assert 0.0 <= linear <= MAX_LINEAR
            assert abs(angular) <= MAX_ANGULAR


def test_slows_down_in_a_bend():
    straight, _ = trail_command(3.0, 0.0)
    bend, turning = trail_command(3.0, 0.3)
    assert 0.0 < bend < straight
    assert turning > 0.0
    assert trail_command(3.0, 1.0)[0] == 0.0    # too sharp: turn first


def test_backs_away_for_a_photo():
    assert photo_command(1.2, 0.0) == (-MAX_BACK, 0.0)
    assert photo_command(2.6, 0.0) == (0.0, 0.0)
    forward, turning = photo_command(0.0, 2.6)
    assert forward == 0.0
    assert turning > 0.0


def test_takes_the_trail_when_it_is_free():
    # The owner went ahead first, and then to the left
    way = find_way(NOTHING, (0.6, 0.0), (1.5, 0.1), (1.6, 1.2))
    assert way == pytest.approx(0.0)
    # Their own legs are not in the way
    assert find_way(box(1.6, 0.0, 0.3), (0.6, 0.0), (1.5, 0.0), (1.6, 0.0)) == 0.0


def test_goes_round_a_box_on_the_short_side():
    near, far, owner = (0.6, 0.0), (1.5, 0.0), (2.4, 0.0)
    assert find_way(box(0.8, -0.15, 0.3), near, far, owner) > 0.1       # past its left
    assert find_way(box(0.8, 0.15, 0.3), near, far, owner) < -0.1
    # A wall right across: nothing to choose, and the safety node stops it
    wall = np.stack([np.full(121, 0.7), np.linspace(-3, 3, 121)], 1)
    assert find_way(wall, near, far, owner) == 0.0


def bench(x, y):
    """Return the points that a LiDAR would see of a thing 1.2 m wide, right across."""
    return np.stack([np.full(61, x), np.linspace(-0.6, 0.6, 61) + y], 1)


def test_goes_round_a_wide_thing_early_if_there_is_no_trail():
    owner = (3.0, 0.0)
    assert abs(find_way(bench(1.4, 0.0), owner, owner, owner)) > 0.3
    # With a trail it goes on: the owner probably walked round it
    assert find_way(bench(1.4, 0.0), (0.7, 0.0), (1.5, 0.0), owner) == 0.0


def test_does_not_dither_in_front_of_a_wide_thing():
    owner = (3.0, 0.0)
    assert find_way(bench(1.2, 0.05), owner, owner, owner) < 0      # the right side is nearer
    # But once it looks to the left, it goes on to the left
    looks = 0.4
    seen = tuple(turn_points(np.array([owner]), looks)[0])
    assert find_way(turn_points(bench(1.2, 0.05), looks), seen, seen, seen) > 0


def test_sees_whether_the_way_to_the_owner_is_clear():
    owner = (1.5, 0.0)
    assert way_is_clear(box(1.5, 0.0, 0.3), owner)      # these are their own legs
    assert way_is_clear(box(0.7, 0.8, 0.2), owner)
    assert not way_is_clear(box(0.7, 0.1, 0.2), owner)


def test_the_trail_remembers_a_corner():
    trail = Trail()
    for i in range(16):
        trail.add(i / 10 + 0.001 * i, 0.0)
    for i in range(1, 11):
        trail.add(1.515, i / 9)
    trail.forget((0.5, 0.0))
    assert trail.steps[0][0] == pytest.approx(0.5, abs=0.06)
    x, y = trail.ahead((0.5, 0.0), 0.6)
    assert (x, y) == (pytest.approx(1.1, abs=0.12), 0.0)    # still before the corner
    assert trail.ahead((0.5, 0.0), 5.0) is None
    trail.add(5.0, 5.0)         # nobody walks that fast
    assert trail.steps == [(5.0, 5.0)]
