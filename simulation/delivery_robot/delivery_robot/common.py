"""
Small helpers that several programs share. The robot's sizes come from robot.yaml, the doors and
paths from street.yaml. The simulation has them in config. The real robot has its own, in the
folder that SATHI_CONFIG names.
"""
import math
import os
from pathlib import Path
import signal

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

SHARE = Path(get_package_share_directory('delivery_robot'))
REAL = 'SATHI_CONFIG' in os.environ
CONFIG = Path(os.environ['SATHI_CONFIG']) if REAL else SHARE / 'config'
ROBOT = yaml.safe_load((CONFIG / 'robot.yaml').read_text())
STREET = {'doors': {}, 'nodes': {}, 'paths': [], 'crossings': []}
if (CONFIG / 'street.yaml').exists():       # the real robot has none before its first map
    STREET = yaml.safe_load((CONFIG / 'street.yaml').read_text())
FRONT_X = ROBOT['bumper_front']
REAR_X = ROBOT['rear_x'] - 0.01     # the lock sticks out a little
HALF_WIDTH = ROBOT['half_width']
KEEP = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)    # late listeners get the last message


def clamp(value, low, high):
    """Limit value to the range low to high."""
    return max(low, min(high, value))


def shortest(angle):
    """Return the same direction as an angle from -pi to pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def heading(q):
    """Return the direction (yaw) of a quaternion, in radians."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def seconds(stamp):
    """Return a ROS time stamp in seconds."""
    return stamp.sec + stamp.nanosec / 1e9


def scan_points(scan):
    """Return what the lidar sees as rows of (x ahead, y left) of the robot, in metres."""
    ranges = np.array(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + ROBOT.get('laser_yaw', 0.0)
    good = np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.05))
    ranges, angles = ranges[good], angles[good]
    points = np.stack([ROBOT['laser_x'] + ranges * np.cos(angles), ranges * np.sin(angles)], 1)
    # the open lid stands inside the robot's own outline
    inside = ((points[:, 0] > REAR_X) & (points[:, 0] < FRONT_X) & (np.abs(points[:, 1]) < HALF_WIDTH))
    return points[~inside]


def to_floor(place, points):
    """Turn points that the robot sees into points on the map. place is (x, y, direction)."""
    c, s = math.cos(place[2]), math.sin(place[2])
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + place[:2]


def to_robot(place, points):
    """Turn points on the map into points as the robot sees them."""
    c, s = math.cos(place[2]), math.sin(place[2])
    return (np.asarray(points) - place[:2]) @ np.array([[c, -s], [s, c]])


def body_distance(points):
    """Return how far each point (x ahead, y left) is from the robot's outline. Inside is 0."""
    x, y = points[..., 0], points[..., 1]
    dx = np.maximum(np.maximum(REAR_X - x, x - FRONT_X), 0)
    dy = np.maximum(np.abs(y) - HALF_WIDTH, 0)
    return np.hypot(dx, dy)


def run(node_class):
    """Run one node until Ctrl+C."""
    signal.signal(signal.SIGINT, lambda *_: None)
    rclpy.init()
    try:
        rclpy.spin(node_class())
    except ExternalShutdownException:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, signal.SIG_IGN)
