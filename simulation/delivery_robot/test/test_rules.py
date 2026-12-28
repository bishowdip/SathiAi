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
    me = SimpleNamespace(way=way, lane=lane, people=[(np.array(person), seen, np.array(person), since, -99.0)], now=lambda: now,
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
    assert watcher(0.0, (1.0, 0.3), 10.0, since=0.0)((0, 0, 0), [])     # so near, it has to stop
    look = watcher(0.0, (1.5, 0.3), 10.0, since=0.0)
    look.me.lane = d.DriveNode.choose_lane(look.me, (0, 0, 0), np.empty((0, 2)))
    assert look.me.lane < 0 and not look((0, 0, 0), [])
    assert watcher(0.0, (1.5, 0.3), 10.0)((0, 0, 0), [])        # a walking person has right of way


def turn_of_the_lidar(lidar, legs, box=None):
    """Return what the lidar sees in a room of 8 x 8 m, with legs (x, y) of 11 cm and a box (x, y) of 40 cm."""
    from types import SimpleNamespace
    x, y, yaw = lidar
    angles = np.linspace(-math.pi, math.pi, 500, endpoint=False) + 0.001        # no beam exactly along a wall
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    far = np.minimum((np.sign(dx) * 4 - x) / dx, (np.sign(dy) * 4 - y) / dy)
    for a, b in legs:
        along = dx * (a - x) + dy * (b - y)
        inside = 0.055 ** 2 - ((a - x) ** 2 + (b - y) ** 2 - along ** 2)
        far = np.where((inside > 0) & (along > 0), np.minimum(far, along - np.sqrt(np.maximum(inside, 0))), far)
    if box:
        sides = np.sort([(box[0] + side - x) / dx for side in (-0.2, 0.2)], 0), np.sort([(box[1] + side - y) / dy for side in (-0.2, 0.2)], 0)
        near, back = np.maximum(sides[0][0], sides[1][0]), np.minimum(sides[0][1], sides[1][1])
        far = np.where((near < back) & (near > 0), np.minimum(far, near), far)
    points = np.stack([x + far * dx, y + far * dy], 1)
    loose = points[np.abs(points).max(1) < 3.9]         # all that is no wall
    return SimpleNamespace(ranges=far, angle_min=angles[0], angle_increment=2 * math.pi / 500), loose


def what_walked(legs, box=None, speed=0.28, turning=0.2, seconds=5.0):
    """Drive a robot past legs(t) and a box, and return all places where the Driving agent saw something walk."""
    from delivery_robot.movers import Movers
    movers, found, x, y, yaw = Movers(), [], -1.5, -0.6, 0.0
    for i in range(round(seconds * 10)):
        x, y, yaw = x + 0.1 * speed * math.cos(yaw), y + 0.1 * speed * math.sin(yaw), yaw + 0.1 * turning * math.sin(i / 8)
        feet = legs(i / 10)
        found += [(i / 10, *spot) for spot in movers.look(i / 10, (x, y, yaw), *turn_of_the_lidar((x, y, yaw), feet, box))]
    return found


def test_a_box_and_someone_who_stands_there_do_not_walk():
    assert not what_walked(lambda t: [(1.0, 0.9), (1.0, 1.1)], box=(0.0, 0.1))


def test_the_lidar_sees_who_walks_beside_the_robot():
    found = what_walked(lambda t: [(0.8, 2.0 - 0.5 * t), (0.8, 2.2 - 0.5 * t)], box=(0.0, 0.1))
    assert found and found[0][0] < 1.6                                  # soon after he begins
    assert all(math.dist(spot, (0.8, 2.1 - 0.5 * t)) < 0.35 for t, *spot in found)


def test_a_person_behind_a_box_is_not_at_the_box():
    from types import SimpleNamespace
    from delivery_robot import people_node as p
    focus = 212 / math.tan(p.VIEW / 2)
    half = 0.25 / 3.0 * focus                   # someone 50 cm wide, 3 m away
    out = []
    me = SimpleNamespace(yolo=SimpleNamespace(find=lambda _: [(212 - half, 20, 212 + half, 200, 0.9)]),
                         people=SimpleNamespace(publish=lambda m: out.append(
                             [q.position.x - p.ROBOT['camera_x'] for q in m.poses])))
    picture = p.Image(height=240, width=424, encoding='bgr8', data=bytes(240 * 424 * 3))
    box = [(p.ROBOT['camera_x'] + 0.8, y) for y in np.linspace(-0.2, 0.2, 40)]
    legs = [(p.ROBOT['camera_x'] + 3.0, y) for y in (-0.1, -0.08, 0.08, 0.1)]
    for points in (box + legs, box):
        me.points = np.array(points)
        p.PeopleNode.on_picture(me, picture)
    assert len(out[0]) == 1 and abs(out[0][0] - 3.0) < 0.1
    assert out[1] == []                         # hidden behind the box: the lidar can't say where


def test_keeps_to_its_own_side_of_a_box():
    from delivery_robot import drive_node as d
    look = watcher(-0.5, (5.9, 0.0), 0.0)
    look.me.lane_time = 0.0
    box = np.array([(x, y) for x in (1.53, 1.7, 1.88) for y in (-0.22, -0.05, 0.12)])
    assert d.DriveNode.choose_lane(look.me, (1.0, 0.4, 0.0), box) > 0
    assert d.DriveNode.choose_lane(look.me, (1.0, -0.4, 0.0), box) < 0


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
