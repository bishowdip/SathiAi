"""
Unit tests: strange sensor values may not stop a program, or fool it.

A real sensor sometimes sends nothing useful: NaN ("not a number"), infinity,
zeros, or a picture with holes. Every program gets some of each here.
"""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from companion_robot.common import LASER_X, seconds
from companion_robot.decision_node import DecisionNode
from companion_robot.find_legs import FindLegs
from companion_robot.find_owner import find_body, FindOwner
from companion_robot.follow_node import FollowNode, STUCK
from companion_robot.gestures import Gestures
from companion_robot.journey_log import JourneyLog
from companion_robot.photo_node import PhotoNode
from companion_robot.predict_owner import PredictOwner
from companion_robot.safety_node import SafetyNode, WAITING
from companion_robot.web_page import WebPage
import cv2
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import (
    BatteryState, CameraInfo, Image, Imu, LaserScan, NavSatFix, NavSatStatus, Range)
from std_msgs.msg import Header, String

STRANGE = (math.nan, math.inf, -math.inf, 0.0, -1.0, 1e9)
MAN = Path(__file__).parent / 'man.png'
# Looks straight ahead from 0.2 m above the floor
CAMERA = (np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]),
          np.array([0.1, 0.0, 0.2]))


@pytest.fixture(scope='module', autouse=True)
def ros(tmp_path_factory):
    """Start ROS for this file, with free folders and any free port."""
    folder = tmp_path_factory.mktemp('data')
    rclpy.init(args=['--ros-args', '-p', f'folder:={folder}', '-p', 'port:=0'])
    yield folder
    rclpy.shutdown()


def scans():
    """Return LiDAR scans that a broken or blinded LiDAR could send."""
    chance = np.random.default_rng(1)
    everything = [[], *([value] * 360 for value in STRANGE)]
    everything += [chance.choice([*STRANGE, 0.5, 2.0], 360).tolist() for _ in range(10)]
    return [LaserScan(angle_min=-math.pi, angle_increment=math.radians(1), range_min=0.15,
                      range_max=12.0, ranges=ranges) for ranges in everything]


def depths(height, width):
    """Return depth pictures with holes and sudden jumps, in metres and in millimetres."""
    chance = np.random.default_rng(2)
    for _ in range(12):
        depth = np.full((height, width), chance.uniform(0.3, 8), np.float32)
        for _ in range(8):      # boxes at other distances
            row, column = chance.integers(0, height), chance.integers(0, width)
            depth[row:row + chance.integers(1, height),
                  column:column + chance.integers(1, width)] = chance.uniform(0.3, 8)
        depth[chance.random(depth.shape) < chance.choice([0.0, 0.3, 0.95])] = np.nan
        yield depth
        yield (np.nan_to_num(depth) * 1000).astype(np.uint16)


def at(time):
    """Return the first part of a message from this time, in seconds."""
    return Header(stamp=Time(seconds=time).to_msg())


def pose(x, y, time=0):
    """Return a place of the owner."""
    msg = PoseStamped()
    msg.header.stamp.sec = time
    msg.pose.position.x, msg.pose.position.y = x, y
    return msg


def fix(latitude, longitude, altitude):
    """Return a GPS place that the receiver itself calls good."""
    return NavSatFix(status=NavSatStatus(status=NavSatStatus.STATUS_FIX),
                     latitude=latitude, longitude=longitude, altitude=altitude)


def camera_info(width):
    """Return how a picture this wide sees."""
    return CameraInfo(k=[width * 0.7, 0.0, width / 2, 0.0, width * 0.7, width / 4, 0.0, 0.0, 1.0])


# The safety node

def ready_safety_node():
    """Return a safety node with fresh, normal data from every sensor."""
    node = SafetyNode()
    node.on_scan(LaserScan(ranges=[3.0] * 8, angle_increment=math.pi / 4, range_min=0.15))
    for side in ('left', 'front', 'right'):
        node.on_sonar(side, Range(range=math.inf))
    order = Twist()
    order.linear.x = 0.3
    node.on_command(order)
    return node


def test_safety_node_drives_with_normal_values():
    assert ready_safety_node().check(0.3, 0.0) == (0.3, 0.0, 'driving')


def test_a_broken_sonar_does_not_hide_another_one():
    node = ready_safety_node()
    node.on_sonar('right', Range(range=0.05))
    node.on_sonar('left', Range(range=math.nan))
    assert node.check(0.3, 0.0)[0] == 0.0


def test_low_things_stop_it_but_not_what_the_lidar_sees_beside_the_path():
    node = ready_safety_node()
    node.on_sonar('left', Range(range=0.42))
    assert node.check(0.3, 0.0)[2] == WAITING   # it hardly moves any more
    node.on_sonar('left', Range(range=0.35))
    assert node.check(0.3, 0.0)[0] == 0.0       # something low, maybe in the path
    # The same echo, but the LiDAR sees a table leg there, beside the path
    ranges = np.full(360, 3.0)
    away, left = 0.43 - LASER_X, 0.24
    ranges[round(math.degrees(math.atan2(left, away)))] = math.hypot(away, left)
    node.on_scan(LaserScan(ranges=ranges.tolist(), angle_increment=math.radians(1),
                           range_min=0.15))
    assert node.check(0.3, 0.0)[0] == 0.3


def test_only_real_measurements_count_as_data():
    node = SafetyNode()
    order = Twist()
    order.linear.x = math.nan
    node.on_command(order)
    assert node.check(node.command.linear.x, 0.0)[:2] == (0.0, 0.0)
    for side in ('left', 'front', 'right'):
        node.on_sonar(side, Range(range=math.nan))
        assert node.times[side] is None


def test_a_lidar_that_sees_nothing_is_not_trusted():
    node = SafetyNode()
    node.on_scan(LaserScan(ranges=[math.inf] * 360, range_min=0.15))
    assert node.times['scan'] is None


def test_one_strange_gyro_value_does_not_blind_it():
    node = SafetyNode()
    for value in STRANGE:
        msg = Imu()
        msg.linear_acceleration.x = value
        node.on_imu(msg)
    node.stopped = None
    lying = Imu()
    lying.linear_acceleration.y = 9.8       # on its side
    for _ in range(40):
        node.on_imu(lying)
    assert node.stopped == 'tilted'


# The other programs

def test_strange_scans():
    safety, follow, legs = SafetyNode(), FollowNode(), FindLegs()
    follow.on_odom(Odometry())
    follow.on_pose(pose(2.5, 0.3))
    legs.places.add(Odometry())
    legs.on_guess(pose(0.0, 1.0))
    for scan in scans():
        safety.on_scan(scan)
        follow.on_scan(scan)
        legs.on_scan(scan)
        assert all(math.isfinite(speed) for speed in follow.speeds())
        assert all(math.isfinite(speed) for speed in safety.check(0.3, 0.5)[:2])


def test_it_turns_with_an_owner_who_walks_back_past_it():
    node = FollowNode()
    node.place = (0.0, 0.0, 0.0)
    for x in np.arange(0.0, 3.0, 0.1):
        node.trail.add(x, 0.0)              # they walked ahead,
    for x in np.arange(3.0, -1.8, -0.1):    # and come back past the robot's left side
        msg = PoseStamped()
        msg.pose.position.x, msg.pose.position.y = float(x), 0.7
        node.on_pose(msg)
        forward, turning = node.speeds()
    assert forward == 0.0
    assert turning > 0.5                    # to them, not on along the old trail


def test_when_something_holds_it_up_it_leaves_the_trail():
    node = FollowNode()
    node.on_odom(Odometry())
    for x in np.arange(0.5, 4.0, 0.1):
        node.trail.add(x, 0.0)              # the owner stepped over something low,
    for y in np.arange(0.0, 2.0, 0.1):
        node.trail.add(4.0, y)              # and now walks to the side
    node.on_pose(pose(4.0, 2.0))
    node.on_safety(String(data=WAITING))
    assert node.speeds()[1] == 0.0          # a cat may go away again
    node.stuck_since -= Duration(seconds=STUCK + 0.1)
    assert node.speeds()[1] > 0.5           # but this stays: turn to the owner
    node.on_safety(String(data='driving'))
    assert node.stuck_since is None


def test_a_carried_robot_forgets_the_old_trail():
    node = FollowNode()
    node.on_state(String(data='FOLLOWING'))
    node.trail.add(1.0, 1.0)
    for state in ('OWNER_LOST', 'SEARCHING', 'FOLLOWING', 'PHOTO_MODE', 'FOLLOWING'):
        node.on_state(String(data=state))
    assert node.trail.steps == [(1.0, 1.0)]     # nobody carried it
    node.on_state(String(data='IDLE'))
    node.on_state(String(data='FOLLOWING'))
    assert node.trail.steps == []


def test_the_lidar_helps_when_the_owner_is_too_near_for_the_camera():
    #  metres ahead, seconds since the camera saw them, and whether the LiDAR may speak
    for ahead, unseen, helps in ((0.8, 0.9, True), (0.8, 0.2, False), (1.6, 0.9, False)):
        node, said = FindLegs(), []
        node.publisher = SimpleNamespace(publish=said.append)
        node.places.add(Odometry())
        node.on_guess(pose(ahead, 0.0))
        node.seen = -unseen
        ranges = np.full(360, 5.0)
        for side in (-0.1, 0.1):        # two legs
            ray = 180 + round(math.degrees(math.atan2(side, ahead - LASER_X)))
            ranges[ray - 1:ray + 2] = math.hypot(ahead - LASER_X, side)
        node.on_scan(LaserScan(angle_min=-math.pi, angle_increment=math.radians(1),
                               range_min=0.15, range_max=12.0, ranges=ranges.tolist()))
        assert bool(said) == helps


def test_a_carried_robot_forgets_the_furniture():
    node = FindLegs()
    node.on_state(String(data='IDLE'))
    node.furniture.add(np.array([[1.0, 1.0]]), 0.0)
    node.on_state(String(data='IDLE'))
    assert node.furniture.cells
    node.on_state(String(data='FOLLOWING'))
    assert not node.furniture.cells
    node.furniture.add(np.array([[1.0, 1.0]]), 0.0)
    node.on_state(String(data='OWNER_LOST'))
    node.on_state(String(data='FOLLOWING'))
    assert node.furniture.cells             # nobody carried it: it stood still by itself


def test_the_page_gets_good_data(ros):
    page = WebPage()
    listeners = {sub.topic_name: sub.callback for sub in page.subscriptions}
    for value in STRANGE:
        listeners['/battery'](BatteryState(voltage=value, percentage=value))
        listeners['/sonar/front'](Range(range=value))
        listeners['/gps/fix'](fix(value, value, value))
        odometry = Odometry()
        odometry.pose.pose.position.x = odometry.twist.twist.linear.x = value
        listeners['/odom'](odometry)
        listeners['/owner/pose'](pose(value, value))
        json.dumps(page.status(), allow_nan=False)
    for scan in scans():
        listeners['/scan'](scan)
        json.dumps(page.status(), allow_nan=False)


def test_the_page_notices_an_ended_program():
    page = WebPage()
    page.get_node_names = lambda: ['find_owner', 'rviz', 'web_page']
    page.look_for_programs()
    assert page.status()['ended'] == []         # the others never ran
    page.get_node_names = lambda: ['web_page']
    page.look_for_programs()
    assert page.status()['ended'] == ['find_owner']


def test_the_journey_file_stays_good(ros):
    log = JourneyLog()
    for value in STRANGE:
        log.on_fix(fix(27.7, 85.3, value))
        log.on_fix(fix(value, 85.3, 1300.0))
    log.save()
    text = next((ros / 'journeys').glob('*.gpx')).read_text()
    ET.fromstring(text)
    assert text.count('<trkpt') == 9        # all but the three without a real place
    assert 'nan' not in text and 'inf' not in text


def test_the_battery_warning_needs_a_real_voltage():
    node = DecisionNode()
    for value in STRANGE:
        node.on_battery(BatteryState(voltage=value))
        node.on_owner(pose(value, value))
        node.update()
    assert not node.low_battery


def test_a_body_in_any_depth_picture():
    chance = np.random.default_rng(3)
    # A fifth of the pixels at 2 m and the rest at 5 m: nothing is in between
    gap = np.full((100, 10), 5.0, np.float32)
    gap[30:36] = 2.0
    assert find_body(gap, (0, 0, 10, 100))[0] in (2.0, 5.0)
    for depth in depths(120, 212):
        for _ in range(30):
            left, right = np.sort(chance.uniform(0, 212, 2))
            top, bottom = np.sort(chance.uniform(0, 120, 2))
            body = find_body(depth, (left, top, right, bottom))
            assert body is None or np.isfinite(body).all()


def test_strange_depth_pictures():
    owner, gestures = FindOwner(), Gestures()
    picture = cv2.imread(str(MAN))
    height, width = picture.shape[:2]
    owner.camera = gestures.camera = CAMERA
    owner.image.get_subscription_count = lambda: 1
    info = camera_info(width)
    gestures.on_info(info)
    colour = owner.bridge.cv2_to_imgmsg(picture, 'bgr8')
    for number, depth in enumerate(depths(height, width)):
        msg = owner.bridge.cv2_to_imgmsg(depth)
        msg.header.stamp.sec = colour.header.stamp.sec = number
        owner.look(colour, msg, info)
        gestures.on_depth(msg)
        gestures.on_owner(pose(2.0, 0.0, number))
    assert gestures.time == number      # it looked at every one of them


def test_a_signal_must_be_held_without_a_gap():
    gestures, arm, sent = Gestures(), (True, False), []
    gestures.publisher.publish = lambda msg: sent.append(msg.data)
    for time in (0.0, 0.6, 5.0, 5.6):       # out of sight for more than 4 s
        gestures.notice(arm, time)
    assert not sent
    gestures.notice(arm, 6.1)
    gestures.notice(arm, 8.0)               # the arm is still out
    assert sent == ['follow']
    for time in (8.5, 9.1):
        gestures.notice((False, False), time)
    for time in (9.2, 9.8, 10.3):
        gestures.notice(arm, time)
    assert sent == ['follow', 'follow']


def test_a_busy_computer_looks_only_at_the_newest_picture():
    owner, looked = FindOwner(), []
    owner.look = lambda image, depth, info: looked.append(seconds(image.header.stamp))
    owner.on_pictures(Image(header=at(1.0)), None, None)
    assert looked == [1.0]          # no odometry at all: the robot stands still
    owner.on_odom(Odometry(header=at(1.9)))
    owner.on_pictures(Image(header=at(2.0)), None, None)
    owner.on_pictures(Image(header=at(2.1)), None, None)
    owner.on_odom(Odometry(header=at(2.05)))
    assert looked == [1.0]          # where was the robot at 2.1?
    owner.on_odom(Odometry(header=at(2.11)))
    owner.on_odom(Odometry(header=at(2.14)))
    assert looked == [1.0, 2.1]
    # As if YOLO needed 0.4 s: the next picture has to wait until this one is done
    owner.set_parameters([Parameter('look_time', value=0.4)])
    for time in (3.0, 3.1, 3.3):
        owner.on_odom(Odometry(header=at(time)))
        owner.on_pictures(Image(header=at(time)), None, None)
    assert looked == [1.0, 2.1]
    owner.on_odom(Odometry(header=at(3.41)))
    owner.on_pictures(Image(header=at(3.42)), None, None)
    assert looked == [1.0, 2.1, 3.0]


def test_photo_camera_without_a_good_picture():
    node = PhotoNode()
    node.on_owner(pose(2.6, 0.0))
    chance = np.random.default_rng(4)
    for picture in (np.zeros((720, 1280, 3), np.uint8),
                    chance.integers(0, 255, (720, 1280, 3), np.uint8),
                    cv2.resize(cv2.imread(str(MAN)), (1280, 720))):
        node.on_picture(node.bridge.cv2_to_imgmsg(picture, 'bgr8'))
        assert abs(node.pan) < 1.4 and abs(node.tilt) < 0.44


def test_owner_stands_still_also_on_a_slow_computer():
    for step in (0.1, 0.7, 1.0):        # seconds between two sightings
        node = PhotoNode()
        for i in range(20):             # he walks, and then he stands
            node.owner.append((2.0 + 0.3 * max(0, 5 - i), 0.0, i * step))
            if i * step < 5 * step + 0.85:
                assert not node.stands_still(i * step + 0.1)
        assert node.stands_still(node.owner[-1][2] + 0.1)
        assert not node.stands_still(node.owner[-1][2] + 3.0)       # that's too old


def test_prediction_without_odometry():
    node = PredictOwner()
    node.on_pose(pose(2.0, 0.0))
    node.update()
