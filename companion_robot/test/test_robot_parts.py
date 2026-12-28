"""The rules inside the robot's other programs."""
import json
import math
import threading
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET

from companion_robot.common import (
    FRONT_X, LASER_X, scan_points, to_floor, to_robot, turn_points)
from companion_robot.decision_node import next_state
from companion_robot.find_legs import find_legs, Furniture
from companion_robot.find_owner import (
    along_floor, choose_owner, difference, find_bodies, find_body, in_metres,
    may_be_first_owner, row_of, shirt_colours)
from companion_robot.gestures import arms_out, meaning
from companion_robot.journey_log import as_gpx
from companion_robot.photo_node import aim_at, correction, MAX_TILT, owner_box
from companion_robot.predict_owner import OwnerFilter
from companion_robot.safety_node import (
    BEAM, free_space, lean, lidar_sees, may_turn, PATH, SLOW_GAP, SONARS, speed_factor, STOP_GAP)
from companion_robot.web_page import make_handler, Server
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan


def points(*rows):
    """Return places round the robot as the LiDAR gives them."""
    return np.array(rows, dtype=float).reshape(-1, 2)


def test_floor_and_robot_view_undo_each_other():
    place = (1.0, -2.0, 0.7)
    assert to_robot(place, *to_floor(place, 0.4, 0.3)) == pytest.approx((0.4, 0.3))
    assert to_robot((0.0, 0.0, math.pi / 2), 0.0, 2.0) == pytest.approx((2.0, 0.0))
    # After a turn to the left, something ahead is on the right
    assert turn_points(points((1, 0)), math.pi / 2)[0] == pytest.approx((0, -1))


def test_scan_points_start_at_the_lidar_and_skip_bad_ones():
    scan = LaserScan(angle_min=0.0, angle_increment=math.pi / 2, range_min=0.15,
                     ranges=[1.0, 2.0, math.inf, 0.05])
    assert scan_points(scan) == pytest.approx(points((1.055, 0.0), (0.055, 2.0)))


# Safety

def test_speed_factor_stops_and_slows():
    assert speed_factor(STOP_GAP) == 0.0
    assert speed_factor(0.1) == 0.0
    assert 0.0 < speed_factor(0.6) < 1.0
    assert speed_factor(math.inf) == 1.0


def test_free_space_ahead_behind_and_beside():
    ahead, behind = free_space(points((1.0, 0.0)))
    assert ahead == pytest.approx(1.0 - 0.161)
    assert behind == math.inf
    ahead, behind = free_space(points((-1.0, 0.0)))
    assert ahead == math.inf
    assert behind == pytest.approx(1.0 - 0.215)
    assert free_space(points((0.5, 0.6))) == (math.inf, math.inf)


def test_nothing_low_in_the_path_is_between_the_beams():
    for gap in (0.3, STOP_GAP, SLOW_GAP):
        for left in np.linspace(-PATH, PATH, 41):
            seen = [to_robot(sensor, FRONT_X + gap, left) for sensor in SONARS.values()]
            assert any(abs(math.atan2(y, x)) < BEAM for x, y in seen)


def test_lidar_sees_what_a_sensor_feels():
    x, y, direction = SONARS['left']
    leg = points(to_floor((x, y, direction), 0.5, 0.05))
    assert lidar_sees(leg, 'left', 0.5)
    assert not lidar_sees(leg, 'left', 0.3)     # something low, in front of the leg
    assert not lidar_sees(leg, 'right', 0.5)
    assert not lidar_sees(leg, 'left', math.inf)
    assert not lidar_sees(points(), 'left', 0.5)


def test_turns_only_where_its_tail_has_room():
    assert may_turn(points((1.0, 0.0)), 1)
    beside_the_tail = points((-0.18, -0.20))
    assert not may_turn(beside_the_tail, 1)     # a left turn swings the tail to the right
    assert may_turn(beside_the_tail, -1)


def test_notices_when_it_leans_over():
    assert lean(np.array([0.0, 0.0, 9.8])) == 0.0
    assert lean(np.array([9.8, 0.0, 9.8])) == pytest.approx(math.pi / 4)
    assert lean(np.zeros(3)) == 0.0     # no reading yet


# The owner

def test_owner_is_chosen_by_shirt_and_place():
    owner, visitor = (2.0, 0.1, 0.1), (2.0, 0.0, 0.9)
    assert choose_owner([visitor, owner], (2.0, 0.0), 0.1) == 1
    assert choose_owner([visitor], (2.0, 0.0), 0.1) is None
    assert choose_owner([(5.0, 0.0, 0.1)], (2.0, 0.0), 0.1) is None   # too far
    assert choose_owner([(5.0, 0.0, 0.1)], (2.0, 0.0), 3.0) == 0
    # Without a view of the shirt, only right after seeing the owner there
    assert choose_owner([(2.0, 0.1, None)], (2.0, 0.0), 0.1) == 0
    assert choose_owner([(2.0, 0.1, None)], (2.0, 0.0), 2.0) is None


def test_first_owner_stands_in_front():
    assert may_be_first_owner(1.5, 0.0)
    assert not may_be_first_owner(2.4, 0.0)
    assert not may_be_first_owner(1.5, 0.7)


def test_shirt_colours_ignore_light_but_not_colour():
    red, dark_red, green = (
        shirt_colours(np.full((20, 20, 3), colour, np.uint8))
        for colour in ((40, 40, 200), (25, 25, 125), (60, 160, 40)))
    assert difference(red, dark_red) < 0.1
    assert difference(red, green) > 0.9


def test_finds_the_body_in_metres_or_millimetres():
    metres = np.full((100, 60), 5.0, np.float32)
    metres[:, 20:40] = 2.0          # a person in front of a wall
    metres[10:14, :] = np.inf
    for depth in (metres, np.where(np.isinf(metres), 0, metres * 1000).astype(np.uint16)):
        away, left, middle, right, row = find_body(in_metres(depth), (10, 0, 50, 100))
        assert away == pytest.approx(2.0)
        assert 20 <= left < middle < right < 40
        assert middle == pytest.approx(30, abs=1)
        assert row == 45
    assert find_body(np.zeros((100, 60), np.uint16), (10, 0, 50, 100)) is None


def test_every_body_belongs_to_one_person():
    ahead = np.full((100, 100), 6.0, np.float32)
    ahead[:, 40:80] = 2.4           # the owner
    ahead[:, 10:46] = 1.9           # a visitor. His arm is in front of the owner
    visitor, owner = (8, 0, 48, 100), (34, 0, 82, 100)
    assert find_body(ahead, owner)[0] == pytest.approx(1.9)      # that arm
    for boxes in ([visitor, owner], [owner, visitor]):
        bodies = dict(zip(boxes, find_bodies(ahead, boxes)))
        assert bodies[owner][0] == pytest.approx(2.4)
        assert bodies[owner][2] == pytest.approx(63, abs=1)
        assert bodies[visitor][0] == pytest.approx(1.9)
    # The same person twice: the second time, only what is behind him is left
    twice = find_bodies(ahead, [visitor, visitor])
    assert [body[0] for body in twice] == pytest.approx([1.9, 2.4])


def test_a_tilted_camera_sees_a_body_at_one_distance():
    tilt, k = 0.5, [300.0, 0, 212, 0, 300.0, 120, 0, 0, 1]
    turned = np.array([[0, math.sin(tilt), math.cos(tilt)], [-1, 0, 0],
                       [0, -math.cos(tilt), math.sin(tilt)]])
    # Depths of a wall 2 m ahead: more for a higher row
    rows = (np.arange(240) - k[5]) / k[4]
    depth = np.repeat((2 / (math.cos(tilt) + rows * math.sin(tilt)))[:, None], 5, 1)
    assert depth[20, 0] > depth[200, 0] + 0.4
    assert along_floor(depth, turned, k) == pytest.approx(np.full((240, 5), 2.0))


def test_row_of_a_height():
    # Level with a camera that looks straight ahead: the middle row
    assert row_of(0.2, 2.0, 0.2, 0.0, 300, 120) == pytest.approx(120)
    assert row_of(1.2, 2.0, 0.2, 0.0, 300, 120) == pytest.approx(120 - 150)
    # Looking up 45 degrees, at something 45 degrees up
    assert row_of(2.2, 2.0, 0.2, math.pi / 4, 300, 120) == pytest.approx(120)


def test_prediction_learns_how_fast_the_owner_walks():
    owner = OwnerFilter()
    for i in range(30):
        owner.seen(1.0 + 0.03 * i, 2.0, 0.1 * i)
    assert owner.at(2.9) == pytest.approx((1.87, 2.0), abs=0.03)
    assert owner.at(3.9) == pytest.approx((2.17, 2.0), abs=0.05)
    owner.seen(5.0, 5.0, 3.0)       # far off: that speed is worth nothing now
    assert owner.at(4.0) == pytest.approx((5.0, 5.0))


def test_lidar_holds_on_to_legs_but_not_to_furniture():
    table_leg = points((2.0, 0.42), (2.0, 0.44))
    owner_legs = points((2.0, -0.1), (2.02, -0.1), (2.0, 0.1), (2.02, 0.1))
    furniture = Furniture()
    furniture.add(table_leg, 0.0)
    everything = np.concatenate([table_leg, owner_legs])
    found = find_legs(everything, (2.0, 0.05), (0.0, 0.0), furniture, 1.0)
    assert found == pytest.approx((2.06, 0.0), abs=0.01)
    assert find_legs(table_leg, (2.0, 0.05), (0.0, 0.0), furniture, 1.0) is None
    assert find_legs(owner_legs, (3.0, 0.0), (0.0, 0.0), furniture, 1.0) is None


def test_lidar_takes_the_middle_of_two_swinging_legs():
    front = points((2.0, 0.22), (1.98, 0.25), (2.0, 0.28))
    back = points((2.0, -0.26), (1.98, -0.24))
    laser, nothing = (0.0, 0.0), Furniture()
    # The guess is a little behind, so the front leg is far from it
    found = find_legs(np.concatenate([back, front]), (2.0, -0.12), laser, nothing, 1.0)
    assert found == pytest.approx((2.04, 0.0), abs=0.02)
    # Somebody else's leg, further from the guess than the owner's two
    other = points((2.0, 0.5), (1.98, 0.53))
    found = find_legs(np.concatenate([back, front, other]), (2.0, 0.02), laser, nothing, 1.0)
    assert found == pytest.approx((2.04, 0.0), abs=0.02)


def test_lidar_forgets_what_has_gone():
    chair, visitor, behind_sofa = (2.0, 0.0), (0.0, 2.0), (-2.0, 0.0)
    furniture = Furniture()
    furniture.add(points(chair, visitor, behind_sofa), 0.0)
    scan = LaserScan(angle_min=-math.pi, angle_increment=math.radians(1), range_min=0.15,
                     ranges=[5.0] * 360)
    scan.ranges[180] = 2.0 - LASER_X        # the chair is still there
    for i in range(-20, 20):
        scan.ranges[i] = 1.0                # and the sofa hides what is behind it
    furniture.forget_gone((0.0, 0.0, 0.0), scan)
    assert furniture.has(chair, 1.0) and furniture.has(behind_sofa, 1.0)
    assert not furniture.has(visitor, 1.0)


# Decisions

def test_decision_goes_through_the_states_of_the_notes():
    assert next_state('IDLE', 0, math.inf, 'follow') == 'IDLE'      # it knows no owner yet
    assert next_state('IDLE', 0, 0.1, 'follow') == 'FOLLOWING'
    assert next_state('FOLLOWING', 9, 0.9) == 'FOLLOWING'
    assert next_state('FOLLOWING', 9, 1.1) == 'OWNER_LOST'
    assert next_state('OWNER_LOST', 1.0, 2.1) == 'OWNER_LOST'
    assert next_state('OWNER_LOST', 2.1, 3.2) == 'SEARCHING'
    assert next_state('SEARCHING', 5, 0.1) == 'FOLLOWING'
    assert next_state('SEARCHING', 14.1, 20) == 'IDLE'
    assert next_state('FOLLOWING', 9, 0.1, 'photo') == 'PHOTO_MODE'
    assert next_state('PHOTO_MODE', 9, 0.1, photo_done=True) == 'FOLLOWING'
    assert next_state('PHOTO_MODE', 9, 0.1, photo_done=True, before_photo='IDLE') == 'IDLE'


def test_stop_and_low_battery_win_from_every_state():
    for state in ('IDLE', 'FOLLOWING', 'OWNER_LOST', 'SEARCHING', 'PHOTO_MODE'):
        assert next_state(state, 0, 0.1, 'follow', stopped=True) == 'EMERGENCY_STOP'
        assert next_state(state, 0, 0.1, 'follow', low_battery=True) == 'IDLE'
        assert next_state(state, 0, 0.1, 'stay') == 'IDLE'
    # After a reset it waits. It doesn't drive off
    assert next_state('EMERGENCY_STOP', 5, 0.1) == 'IDLE'


# Gestures and photos

def test_an_arm_has_nothing_under_it():
    area = 0.001
    arm = [(0.0, 0.6, 1.4)] * 20
    wall = arm + [(0.0, 0.6, 0.8)] * 20
    other_arm = [(0.0, -0.6, 1.4)] * 20
    for people, answer in ((arm, (True, False)), (wall, (False, False)),
                           (arm + other_arm, (True, True))):
        assert arms_out(np.array(people), np.full(len(people), area)) == answer


def test_what_a_signal_means():
    assert meaning((True, False), 'IDLE') == 'follow'
    assert meaning((True, False), 'FOLLOWING') == 'stay'
    assert meaning((True, True), 'FOLLOWING') == 'photo'
    assert meaning((False, False), 'IDLE') is None


def test_photo_camera_turns_to_the_owner():
    pan, tilt = aim_at(2.0, 1.0, 1.2)
    assert pan > 0.3            # they are on the left
    assert tilt == -MAX_TILT or -MAX_TILT < tilt < 0.0      # and up
    # A person right of the middle, and too low in the picture
    pan, tilt = correction((800, 300, 1000, 700), 1280, 720)
    assert pan < 0.0
    assert tilt > 0.0
    boxes = [(100, 0, 200, 700, 0.9), (600, 0, 700, 700, 0.4)]
    assert owner_box(boxes, 640, 1280) == boxes[1]
    assert owner_box(boxes, 1200, 1280) is None


# Journeys and the monitoring page

def test_journey_is_a_good_gpx_file():
    text = as_gpx('A & B', [(27.7, 85.3, 1300.0, '2026-01-01T00:00:00Z')] * 2,
                  [(27.7, 85.3, 1300.0, '2026-01-01T00:00:00Z', 'one.jpg')])
    space = '{http://www.topografix.com/GPX/1/1}'
    gpx = ET.fromstring(text.encode())
    assert len(list(gpx.iter(space + 'trkpt'))) == 2
    assert gpx.find(f'{space}wpt/{space}name').text == 'one.jpg'
    assert gpx.find(f'{space}trk/{space}name').text == 'A & B'


class PretendNode:
    """What the web server needs from the node."""

    page = b'the page'
    folder = '/nowhere'

    def __init__(self):
        self.asked = []

    def status(self):
        return {'state': 'IDLE'}

    def picture(self):
        return None

    def photos(self):
        return []

    def ask(self, word):
        self.asked.append(word)


def test_page_takes_commands_only_from_itself():
    node = PretendNode()
    server = Server(('127.0.0.1', 0), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    address = f'http://127.0.0.1:{server.server_address[1]}'

    def ask(path, **options):
        try:
            with urllib.request.urlopen(
                    urllib.request.Request(address + path, **options), timeout=5) as answer:
                return answer.status, answer.read()
        except urllib.error.HTTPError as error:
            return error.code, error.read()
    try:
        assert ask('/') == (200, b'the page')
        assert json.loads(ask('/status.json')[1]) == {'state': 'IDLE'}
        assert ask('/picture.jpg')[0] == 404
        assert ask('/photos/../../etc/passwd')[0] == 404
        assert ask('/command/stop', method='POST')[0] == 403    # another web site
        ours = {'X-Sathi': '1'}
        assert ask('/command/dance', method='POST', headers=ours)[0] == 403
        assert ask('/command/stop', method='POST', headers=ours)[0] == 200
        assert node.asked == ['stop']
    finally:
        server.shutdown()
        server.server_close()
