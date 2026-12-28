"""Quick tests without Gazebo: the way, the board's rules, the safety rules and the lock."""
import math

from delivery_robot.board_rules import Guard, PERIOD
from delivery_robot.common import STREET
from delivery_robot.delivery_node import fingerprint, may_unlock
from delivery_robot.drive_node import choose_steer
from delivery_robot.route import Streets
from delivery_robot.safety_node import lidar_sees, speed_factor
import numpy as np


def test_every_door_has_a_way_there_and_back():
    streets = Streets(STREET)
    for door, d in STREET['doors'].items():
        assert streets.find((0, 0), door)[1][-1] == door
        assert streets.find(d['mark'], 'home')[1][-1] == 'home'


def test_a_blocked_path_means_another_way():
    streets = Streets(STREET)
    assert 's1' in streets.find((0, 0), '2')[1]
    block = [streets.way_ahead((2.5, 0), ['home', 's1', 's2', '2'])]
    way = streets.find((2.5, 0), '2', block)[1]
    assert way[0] == 'home' and 's1' not in way and way[-1] == '2'
    everything = [(edge, end) for edge in streets.edges for end in edge]
    assert streets.find((2.5, 0), '2', everything) == (None, None)


def shut_box():
    """Return a board that has found its box locked."""
    guard = Guard()
    for i in range(60):
        guard.lid(True, i * PERIOD - 2)
    assert not guard.box_open
    return guard


def drive(guard, forward, seconds, start, send=True):
    for i in range(round(seconds / PERIOD)):
        now = start + i * PERIOD
        if send:
            guard.command(forward, 0.0, now)
        guard.update(now)
    return start + seconds


def test_board_needs_a_zero_first_and_stops_without_commands():
    guard = shut_box()
    t = drive(guard, 0.3, 1, 0)
    assert guard.motion[0] == 0 and guard.status(t - PERIOD) == 'waiting for speed 0'
    t = drive(guard, 0.0, 0.1, t)
    t = drive(guard, 0.3, 1, t)
    assert math.isclose(guard.motion[0], 0.3)
    drive(guard, 0, 0.45, t, send=False)
    assert guard.motion[0] == 0         # within 0.5 s


def test_box_and_wheels_never_at_the_same_time():
    guard = shut_box()
    t = drive(guard, 0.0, 0.1, 0)
    assert guard.may_open(t)
    t = drive(guard, 0.3, 1, t)
    assert not guard.may_open(t)
    guard.sense('box open', True)
    drive(guard, 0.3, 0.5, t)
    assert guard.motion == (0.0, 0.0)


def test_bumper_allows_only_slow_backing_up():
    guard = shut_box()
    t = drive(guard, 0.0, 0.1, 0)
    t = drive(guard, 0.3, 1, t)
    guard.sense('bumper', True)
    guard.update(t)
    assert guard.motion[0] == 0
    drive(guard, -0.3, 1, t)
    assert math.isclose(guard.motion[0], -0.1)


def test_only_the_right_link_at_the_door_opens_the_box():
    order = {'secret': fingerprint('right')}
    assert may_unlock('ARRIVED', order, 'right')[0]
    assert not may_unlock('ARRIVED', order, 'wrong')[0]
    assert not may_unlock('ARRIVED', order, None)[0]
    assert not may_unlock('ARRIVED', None, 'right')[0]
    for state in ('DRIVING', 'RETURNING', 'LOADING', 'OPEN', 'NEEDS_HELP', 'EMERGENCY_STOP'):
        assert not may_unlock(state, order, 'right')[0]


def test_safety_and_steering():
    assert speed_factor(0.2) == 0 and speed_factor(1.0) == 1
    assert lidar_sees(np.array([[0.8, 0.1]]), 0.5) and not lidar_sees(np.empty((0, 2)), 0.5)
    assert abs(choose_steer(np.empty((0, 2)), (0.7, 0.0))[1]) < 1e-9
    ring = np.array([[math.cos(a) * 0.45, math.sin(a) * 0.45] for a in np.linspace(-1.5, 1.5, 60)])
    assert choose_steer(ring, (0.7, 0.0)) is None


def watcher(lane, person, seen, since=9.0, now=10.0):
    """Return a Driving agent without ROS: on a straight way along x, one person known since `seen`."""
    from types import SimpleNamespace
    from delivery_robot import drive_node as d
    way = d.Way([(0.0, 0.0), (6.0, 0.0)], None)
    me = SimpleNamespace(way=way, lane=lane, people=[(np.array(person), seen, np.array(person), since)], now=lambda: now,
                         walls=SimpleNamespace(distance=lambda p: np.full(len(p), 9.0)))

    def look(place, floor):
        d.DriveNode.follow_people(me, place, np.array(floor, float).reshape(-1, 2))
        return d.DriveNode.person_in_way(me, place)
    look.me = me
    return look


def test_waits_for_a_person_near_its_lane():
    assert not watcher(0.0, (1.0, 1.0), 10.0)((0, 0, 0), [])    # far enough beside the way
    assert watcher(0.5, (1.0, 1.0), 10.0)((0, 0.5, 0), [])      # but not when it drives on that side


def test_remembers_a_person_beside_it():
    legs = [(0.1, 0.5), (0.1, 0.55)]
    assert watcher(0.0, (0.1, 0.5), 6.0)((0, 0, 0), legs)       # out of the picture, the lidar still sees them
    assert not watcher(0.0, (0.1, 0.5), 6.0)((0, 0, 0), [])     # they went away


def test_goes_round_someone_who_stands_there():
    from delivery_robot import drive_node as d
    look = watcher(0.0, (1.5, 0.3), 10.0, since=0.0)
    assert look((0, 0, 0), [])
    look.me.lane = d.DriveNode.choose_lane(look.me, (0, 0, 0), np.empty((0, 2)))
    assert look.me.lane < 0 and not look((0, 0, 0), [])
    assert watcher(0.0, (1.5, 0.3), 10.0)((0, 0, 0), [])        # a walking person has right of way


def board(guard, t, seconds, lid):
    for _ in range(round(seconds / PERIOD)):
        t += PERIOD
        guard.lid(lid, t)
    return t


def test_box_waits_for_lid_and_lock():
    guard = Guard()
    t = board(guard, 0.0, 0.7, True)
    assert guard.box_open
    t = board(guard, t, 0.3, True)
    assert not guard.box_open
    assert guard.box(True, t) and guard.box_open and not guard.lock_shut
    guard.box(False, t)
    t = board(guard, t, 30, False)      # however long the lid stays open
    assert guard.box_open and not guard.lock_shut
    t = board(guard, t, 0.4, True)
    assert guard.lock_shut and guard.box_open
    board(guard, t, 0.6, True)
    assert not guard.box_open


def test_lid_forced_open_needs_a_new_lock_wish():
    guard = Guard()
    t = board(guard, 0.0, 1.0, True)
    t = board(guard, t, 0.1, False)
    assert guard.box_open
    t = board(guard, t, 5, True)
    assert guard.box_open
    guard.box(False, t)
    board(guard, t, 1, True)
    assert not guard.box_open
