"""Small helpers and robot sizes that several programs share."""
from collections import deque
import math
import signal

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

# The robot's shape from the 3D design, in metres. x is ahead of the point
# between the drive wheels, y is to the left of it.
LASER_X = 0.055         # the LiDAR
FRONT_X = 0.161         # front of the bumper
REAR_X = -0.215         # rear edge of the decks
HALF_WIDTH = 0.154      # outside of the wheels


def clamp(value, low, high):
    """Limit value to the range low to high."""
    return max(low, min(high, value))


def distance(a, b):
    """Return the distance between two points on the floor."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def shortest(angle):
    """Return the same direction as an angle from -pi to pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def heading(q):
    """Return the direction (yaw) of a quaternion, in radians."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def rotation(q):
    """Return a quaternion as a 3 x 3 matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def seconds(stamp):
    """Return a ROS time stamp in seconds."""
    return stamp.sec + stamp.nanosec / 1e9


def scan_points(scan):
    """Return what the LiDAR sees as rows of (x ahead, y left), in metres."""
    ranges = np.array(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    good = np.isfinite(ranges) & (ranges >= scan.range_min)
    ranges, angles = ranges[good], angles[good]
    return np.stack([LASER_X + ranges * np.cos(angles),
                     ranges * np.sin(angles)], 1)


def turn_points(points, angle):
    """Return points as the robot sees them after it turns by this angle."""
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, -s], [s, c]])


def to_robot(place, x, y):
    """
    Return a point on the floor as the robot sees it: (x ahead, y left).

    place is the robot's own (x, y, direction).
    """
    dx, dy = x - place[0], y - place[1]
    c, s = math.cos(place[2]), math.sin(place[2])
    return c * dx + s * dy, -s * dx + c * dy


def to_floor(place, x, y):
    """Return what the robot sees at (x ahead, y left) as a point on the floor."""
    c, s = math.cos(place[2]), math.sin(place[2])
    return place[0] + c * x - s * y, place[1] + s * x + c * y


class Places:
    """Where the robot was in the last 2 seconds, from /odom."""

    def __init__(self):
        self.places = deque(maxlen=60)

    def add(self, msg):
        """Remember one odometry message."""
        pose = msg.pose.pose
        self.places.append((seconds(msg.header.stamp),
                            (pose.position.x, pose.position.y, heading(pose.orientation))))

    def known(self, time):
        """Return True if /odom has come this far, or doesn't come at all."""
        return not self.places or self.places[-1][0] >= time

    def at(self, time):
        """Return the robot's (x, y, direction) at this time, or None."""
        if not self.places:
            return None
        return min(self.places, key=lambda place: abs(place[0] - time))[1]


def run(node_class):
    """Run one node until Ctrl+C."""
    # Leave Ctrl+C to ROS. It ends the program between two messages, not halfway
    signal.signal(signal.SIGINT, lambda *_: None)
    rclpy.init()
    try:
        rclpy.spin(node_class())
    except ExternalShutdownException:
        pass
    except Exception:
        if rclpy.ok():
            raise       # a real error, not one from stopping
    finally:
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # launch sends it a second time
