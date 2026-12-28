"""The parts that exist only in the simulation, and the files that it uses."""
from itertools import count
import math
from pathlib import Path
import re
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from companion_robot.common import LASER_X
from companion_robot.photo_node import LENS
from companion_robot.pretend_camera import seen_from
from companion_robot.safety_node import SONARS
from companion_robot.trials import body_gap, DETAILS, free_world, Lab, TESTS
from companion_robot.virtual_esp32 import motor_command, ramp, SLOW, TOP_SPEED, volts
from companion_robot.walker import act, swing, walk_command
from companion_robot.yolo import PersonDetector
import cv2
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parent.parent


# The virtual ESP32

def test_board_stops_the_motors_by_itself():
    assert motor_command(0.3, 0.2, set()) == (0.3, 0.2)
    assert motor_command(9.0, 0.0, set()) == (TOP_SPEED, 0.0)
    for reason in ('stop button', 'no command', 'battery empty'):
        assert motor_command(0.3, 0.2, {reason}) == (0.0, 0.0)
    for reason in ('bumper', 'front edge'):     # only slowly backwards
        assert motor_command(0.3, 0.2, {reason}) == (0.0, 0.0)
        assert motor_command(-0.3, 0.2, {reason}) == (-SLOW, 0.0)
    assert motor_command(-0.3, 0.0, {'rear edge'}) == (0.0, 0.0)
    assert motor_command(0.3, 0.0, {'rear edge'}) == (SLOW, 0.0)
    assert motor_command(0.3, 0.0, {'front edge', 'rear edge'}) == (0.0, 0.0)


def test_board_rests_within_half_a_second():
    speed, time = 0.3, 0.2      # it notices after 0.2 s that commands stopped
    while speed > 0.0:
        speed = ramp(speed, 0.0, 0.5, 1.5)
        time += 0.02
    assert speed == 0.0
    assert time <= 0.5


def test_battery_voltage_falls_with_its_charge():
    assert volts(100) == pytest.approx(12.6)
    assert volts(50) == pytest.approx(11.5)
    assert volts(3) < 10.5      # here the motors stop


# The camera and the people

def test_camera_view():
    assert seen_from((0, 0, 0), (2, 0)) == (2, 0)
    assert seen_from((0, 0, math.pi), (2, 0)) is None       # behind it
    assert seen_from((0, 0, 0), (9, 0)) is None             # too far
    assert seen_from((1, 1, math.pi / 2), (1, 3)) == pytest.approx((2, 0))


def test_people_follow_their_script():
    here = (0.0, 0.0, 0.0, (5.0, 0.0))      # x, y, direction, the robot's place
    assert act('3,0', 0.0, *here, speed=0.2) == (0.2, 0.0, (0.0, 0.0), False)
    assert act('0.1,0', 0.0, *here)[3]                      # he is there
    assert act('0,3', 0.0, *here)[0] == 0.0                 # turn first
    assert act('wait:5', 4.0, *here)[3] is False
    assert act('wait:5', 5.1, *here)[3] is True
    assert act('left', 1.0, *here)[2][0] > 1.4
    assert act('left', 1.0, *here)[2][1] == 0.0
    assert act('face', 0.0, *here)[3]                       # he looks at it already


def test_people_walk_to_their_target():
    x, y, direction = 0.0, 0.0, 0.0
    for _ in range(1000):
        forward, turning = walk_command(x, y, direction, (1.0, 2.0))
        direction += 0.02 * turning
        x += 0.02 * forward * math.cos(direction)
        y += 0.02 * forward * math.sin(direction)
        if math.hypot(x - 1.0, y - 2.0) < 0.15:
            return
    raise AssertionError('he never got there')


def test_legs_swing_only_while_he_walks():
    assert swing(0.225, 0.25) == pytest.approx(0.4)
    assert swing(0.675, 0.25) == pytest.approx(-0.4)
    assert swing(0.225, 0.0) == 0.0


def test_yolo_finds_the_man_in_a_picture():
    detector = PersonDetector(PACKAGE / 'models' / 'yolov8n_person.onnx')
    picture = cv2.imread(str(PACKAGE / 'test' / 'man.png'))
    people = detector.find(picture)
    assert len(people) == 1
    left, top, right, bottom, score = people[0]
    assert score > 0.7
    assert left < picture.shape[1] / 2 < right      # he stands in the middle
    assert bottom - top > 0.8 * picture.shape[0]    # and fills the height
    assert detector.find(np.full((240, 424, 3), 200, np.uint8)) == []


# The test program

def test_space_between_robot_and_box():
    assert body_gap((0, 0, 0), (1.161, 0, 0), (1.0, 1.0)) == pytest.approx(0.5)
    assert body_gap((0, 0, 0), (0, 0.654, 0), (0.4, 0.4)) == pytest.approx(0.3)
    assert body_gap((0, 0, 0), (0.2, 0, 0), (0.4, 0.4)) == 0.0


def test_two_tests_never_share_a_world():
    (one, first), (two, second) = free_world(), free_world()
    assert one != two
    first.close()
    again, third = free_world()
    assert again == one
    second.close()
    third.close()


def test_a_failed_run_is_written_down(tmp_path):
    moment = [1.5, 0.0, 0.0, 90.0, 1.5, 0.0, 'FOLLOWING', 'driving', 0.3, 0.0, None, 0.02]
    Lab.save_details(SimpleNamespace(details=[moment]), tmp_path / 'run.csv')
    lines = (tmp_path / 'run.csv').read_text().splitlines()
    assert lines == [','.join(DETAILS), '1.5,0.0,0.0,90.0,1.5,0.0,FOLLOWING,driving,0.3,0.0,,0.02']


@pytest.mark.parametrize('name', ('stop', 'unplug', 'lifted', 'obstacles'))
def test_a_robot_that_never_moves_fails(name):
    """It stops at once and touches nothing, but that proves nothing."""
    clock = count()
    lab = Mock(new=False, wheel_speed=0.0, true={'robot': (0.0, 0.0, 0.0)},
               last={'/safety/status': 'tilted'}, now=lambda: next(clock))
    lab.drives.return_value = False
    lab.wait.side_effect = lambda limit, until=None: bool(until and until())
    good, _, reason = TESTS[name][3](lab, 1)
    assert not good
    assert reason in ('was not driving', 'never came near the box')


def test_targets_are_those_of_the_notes():
    targets = {name: test[:2] for name, test in TESTS.items()}
    assert targets['stop'] == (20, 20)
    assert targets['unplug'] == (10, 10)
    assert targets['following'] == (20, 18)
    assert targets['crossing'] == (20, 19)
    assert targets['obstacles'] == (20, 20)
    assert targets['gestures'] == (60, 54)


# The files

def test_sensors_sit_where_the_programs_think():
    robot = ET.parse(PACKAGE / 'urdf' / 'companion.urdf').getroot()
    joints = {joint.get('name'): joint.find('origin') for joint in robot.findall('joint')}
    page = (PACKAGE / 'web' / 'index.html').read_text()
    for side, (x, y, direction) in SONARS.items():
        origin = joints[f'sonar_{side}_joint']
        assert [float(v) for v in origin.get('xyz').split()[:2]] == [x, y]
        assert float(origin.get('rpy', '0 0 0').split()[2]) == direction
        assert f"['{side}', {x:g}, {y:g}, {direction:g}]" in page
    assert float(joints['laser_frame_joint'].get('xyz').split()[0]) == LASER_X
    # The photo camera turns on the axis of its pan servo, and its lens is higher up
    chain = np.array([joints[name].get('xyz').split() for name in (
        'base_joint', 'camera_pan_joint', 'camera_tilt_joint', 'photo_frame_joint')], float)
    assert tuple(chain[1, :2]) == LENS[:2]
    assert chain[:, 2].sum() == pytest.approx(LENS[2], abs=0.001)


def test_robot_model_is_one_tree():
    robot = ET.parse(PACKAGE / 'urdf' / 'companion.urdf').getroot()
    links = {link.get('name') for link in robot.findall('link')}
    children = [j.find('child').get('link') for j in robot.findall('joint')]
    parents = {j.find('parent').get('link') for j in robot.findall('joint')}
    assert len(children) == len(set(children))
    assert links - set(children) == {'base_footprint'}
    assert parents <= links
    for mesh in robot.iter('mesh'):
        name = mesh.get('filename').replace('package://companion_robot/', '')
        assert (PACKAGE / name).is_file()
    for inertia in robot.iter('inertia'):
        a, b, c = (float(inertia.get(k)) for k in ('ixx', 'iyy', 'izz'))
        assert min(a, b, c) > 0
        assert a + b > c and b + c > a and a + c > b


def test_gps_is_a_few_metres_off():
    """Gazebo adds this noise in degrees, and one degree is 111 km."""
    robot = ET.parse(PACKAGE / 'urdf' / 'companion.urdf').getroot()
    noise = robot.find('.//navsat/position_sensing/horizontal/noise/stddev')
    assert 0.5 < float(noise.text) * 111000 < 5.0


def test_every_topic_of_robot_and_man_has_a_bridge():
    bridge = (PACKAGE / 'config' / 'bridge.yaml').read_text()
    bridged = set(re.findall(r'\b(?:gz_)?topic_name: (\S+)', bridge))
    robot = ET.parse(PACKAGE / 'urdf' / 'companion.urdf').getroot()
    wanted = {sensor.find('topic').text for sensor in robot.iter('sensor')
              if sensor.find('topic') is not None and sensor.get('type') != 'depth_camera'}
    man = (PACKAGE / 'models' / 'man.sdf').read_text()
    for person in ('owner', 'visitor'):
        wanted |= {topic.text for topic in ET.fromstring(
            man.replace('NAME', person)).iter('topic')}
    missing = {topic for topic in wanted if not any(
        name == topic or name.startswith(topic + '/') for name in bridged)}
    assert not missing


def test_messages_do_not_go_through_shared_memory():
    """That way, a program could stop hearing all the others."""
    settings = ET.parse(PACKAGE / 'config' / 'fastdds.xml').getroot()
    space = '{http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles}'
    assert [kind.text for kind in settings.iter(space + 'type')] == ['UDPv4']
    assert [usual.text for usual in settings.iter(space + 'useBuiltinTransports')] == ['false']
    assert "'fastdds.xml'" in (PACKAGE / 'launch' / 'robot.launch.py').read_text()


def test_worlds_are_good_files():
    for place in ('home', 'park'):
        world = ET.parse(PACKAGE / 'worlds' / (place + '.sdf')).getroot().find('world')
        assert world.get('name') == place
