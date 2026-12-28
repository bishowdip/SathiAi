"""
Follow the owner: read the owner's position, publish /cmd_vel_raw.

What it does depends on /robot/state from the decision node:
FOLLOWING    walk where the owner walked, and stop 1.5 m from them. If something
             is in the way that the LiDAR sees, go round it. If something
             holds it up for 2 seconds, forget the trail and turn to the owner:
             they can lead it round from anywhere
SEARCHING    turn on the spot, towards the side where the owner went
PHOTO_MODE   back away to 2.6 m, so that the whole owner fits in the photo
other        stand still

Without a decision node it simply follows. The notes test it that way.
"""
import math

from companion_robot.common import (
    clamp, distance, FRONT_X, heading, run, scan_points, to_floor, to_robot, turn_points)
from companion_robot.safety_node import WAITING
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

TARGET_DISTANCE = 1.5   # metres
MAX_LINEAR = 0.3        # m/s, slow for first tests
MAX_ANGULAR = 0.8       # rad/s
LOST_TIMEOUT = 1.0      # seconds
STATE_TIMEOUT = 1.0     # seconds: stop if the decision node goes silent
SEARCH_TURN = 0.5       # rad/s
PHOTO_DISTANCE = 2.6    # metres
PHOTO_ANGLE = 0.3       # radians: the servos do the rest
MAX_BACK = 0.2          # m/s. It backs away over ground that it just crossed

STEP = 0.1              # metres between two places that it remembers
JUMP = 1.0              # metres: further, and it didn't see how the owner got there
NEAR = 0.6              # metres: it steers for the owner's trail this far ahead
FAR = 1.5               # metres: and for this part if something is in the way
OWNER_SIZE = 0.5        # metres round the owner that are not an obstacle
ROOM = (0.30, 0.25, 0.21)   # metres: half the width it wants free, best first
TIGHT = 0.3             # radians: it turns this much further to get the next better width
TAIL = -0.25            # metres: the rear of the robot needs room too
MAX_DETOUR = 60         # degrees
TRAIL_TURN = 2.0        # rad/s for each radian that it is off the trail
STUCK = 2.0             # seconds that something holds it up: then it leaves the trail


def follow_command(x, y):
    """
    Return (linear, angular) speeds for an owner at (x, y).

    x is metres ahead of the robot, y is metres to the left.
    """
    away = math.hypot(x, y)
    angle = math.atan2(y, x)

    linear = clamp(0.5 * (away - TARGET_DISTANCE), 0.0, MAX_LINEAR)
    if abs(angle) > 0.6:
        linear = 0.0    # turn towards the owner before driving

    angular = clamp(1.2 * angle, -MAX_ANGULAR, MAX_ANGULAR)
    return linear, angular


def trail_command(away, direction):
    """
    Return the speeds to walk in this direction: first turn, then drive.

    away is the distance to the owner, in metres.
    """
    linear = follow_command(away * math.cos(direction), away * math.sin(direction))[0]
    return (linear * clamp(1 - 2 * abs(direction), 0.2, 1.0),
            clamp(TRAIL_TURN * direction, -MAX_ANGULAR, MAX_ANGULAR))


def photo_command(x, y):
    """Return the speeds that make room for a photo, facing the owner."""
    missing = PHOTO_DISTANCE - math.hypot(x, y)
    angular = follow_command(x, y)[1]
    return (-clamp(missing, 0.05, MAX_BACK) if missing > 0.1 else 0.0,
            angular if abs(math.atan2(y, x)) > PHOTO_ANGLE else 0.0)


def is_free(points, direction, far, room):
    """Return True if nothing is in the way for this far, in this direction."""
    ahead = turn_points(points, direction)
    return not ((ahead[:, 0] > TAIL) & (ahead[:, 0] < far)
                & (np.abs(ahead[:, 1]) < room)).any()


def not_owner(points, owner):
    """Return the points that are not the owner's legs."""
    return points[np.hypot(points[:, 0] - owner[0], points[:, 1] - owner[1]) > OWNER_SIZE]


def way_is_clear(points, owner):
    """Return True if the LiDAR sees nothing between the robot and the owner."""
    return is_free(not_owner(points, owner), math.atan2(owner[1], owner[0]),
                   math.hypot(*owner) - OWNER_SIZE, ROOM[0])


def find_way(points, near, far, owner):
    """
    Return the direction to walk in, in radians.

    points is what the LiDAR sees. near and far are two places on the owner's
    trail, and owner is where they are now, all as (x ahead, y left). It takes
    the trail if that is free. Otherwise it goes round the thing in the way,
    with a small turn and plenty of room. The side that it already looks to
    counts as nearer, or it would dither in front of a wide thing.
    """
    others = not_owner(points, owner)
    reach = min(math.hypot(*owner) - OWNER_SIZE, FAR)
    direction = math.atan2(near[1], near[0])
    if is_free(others, direction, min(reach, math.hypot(*near) + FRONT_X), ROOM[0]):
        return direction
    straight = math.atan2(far[1], far[0])
    ways = []
    for degrees in range(-MAX_DETOUR, MAX_DETOUR + 1, 5):
        turn = math.radians(degrees)
        for i, room in enumerate(ROOM):
            cost = abs(turn) + abs(straight + turn) / 2 + TIGHT * i
            ways.append((cost, straight + turn, room))
    for _, way, room in sorted(ways):
        if is_free(others, way, reach, room):
            return way
    return straight     # no way round: the safety node stops in time


class Trail:
    """
    The places where the owner walked, on the floor.

    The owner walks round tables, steps and holes. A robot that takes the same
    way keeps clear of them too, even of those that its sensors miss.
    """

    def __init__(self):
        self.steps = []

    def add(self, x, y):
        """Remember where the owner is. Begin again if they jumped."""
        if self.steps and distance(self.steps[-1], (x, y)) > JUMP:
            self.steps = []
        if not self.steps or distance(self.steps[-1], (x, y)) > STEP:
            self.steps.append((x, y))

    def forget(self, place):
        """Forget the part of the trail that the robot has walked too."""
        if self.steps:
            away = [distance(step, place) for step in self.steps]
            self.steps = self.steps[away.index(min(away)):]

    def ahead(self, place, far):
        """Return the first step this far from the robot, or None."""
        return next((step for step in self.steps if distance(step, place) > far), None)


class FollowNode(Node):
    """Drive towards the owner, and stop when the owner is lost."""

    def __init__(self):
        super().__init__('follow_node')
        self.lost_timeout = self.declare_parameter('lost_timeout', LOST_TIMEOUT).value
        self.position = None
        self.last_seen = None
        self.state = None
        self.state_time = None
        self.points = np.empty((0, 2))
        self.place = None           # the robot's (x, y, direction) on the floor
        self.trail = Trail()
        self.stuck_since = None     # when something began to hold it up
        self.create_subscription(PoseStamped, '/owner/pose', self.on_pose, 10)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/safety/status', self.on_safety, 10)
        # Raw command: only the Safety node may publish /cmd_vel.
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(0.1, self.update)

    def on_pose(self, msg):
        """Remember where the owner is and when they were seen."""
        self.position = (msg.pose.position.x, msg.pose.position.y)
        self.last_seen = self.get_clock().now()
        if self.place is not None:
            self.trail.add(*to_floor(self.place, *self.position))

    def on_state(self, msg):
        """Remember what the robot is doing. After a wait, it goes straight to the owner."""
        if msg.data == 'FOLLOWING' and self.state == 'IDLE':
            self.trail = Trail()    # someone may have carried the robot meanwhile
        self.state = msg.data
        self.state_time = self.get_clock().now()

    def on_scan(self, msg):
        """Remember what the LiDAR sees."""
        self.points = scan_points(msg)

    def on_odom(self, msg):
        """Remember where the robot is."""
        pose = msg.pose.pose
        self.place = (pose.position.x, pose.position.y, heading(pose.orientation))

    def on_safety(self, msg):
        """Notice when something in the way holds it up."""
        if msg.data != WAITING:
            self.stuck_since = None
        elif self.stuck_since is None:
            self.stuck_since = self.get_clock().now()

    def age(self, stamp):
        """Return how many seconds ago something came."""
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    def speeds(self):
        """Return the (linear, angular) speeds for this moment."""
        state = self.state or 'FOLLOWING'
        if self.state_time is not None and self.age(self.state_time) > STATE_TIMEOUT:
            return 0.0, 0.0
        if state == 'SEARCHING' and self.position is not None:
            return 0.0, math.copysign(SEARCH_TURN, self.position[1])
        if self.last_seen is None or self.age(self.last_seen) > self.lost_timeout:
            return 0.0, 0.0

        x, y = self.position
        if state == 'PHOTO_MODE':
            return photo_command(x, y)
        if state != 'FOLLOWING':
            return 0.0, 0.0
        if math.hypot(x, y) < TARGET_DISTANCE + 0.1 or self.place is None:
            if way_is_clear(self.points, (x, y)):
                self.trail = Trail()        # or it walks the old one if they turn round
            return follow_command(x, y)     # near enough: turn to the owner
        if self.stuck_since is not None and self.age(self.stuck_since) > STUCK:
            self.trail = Trail()    # it leads through the thing in the way
        self.trail.forget(self.place)
        near, far = [to_robot(self.place, *step) if step else (x, y)
                     for step in (self.trail.ahead(self.place, NEAR),
                                  self.trail.ahead(self.place, FAR))]
        return trail_command(math.hypot(x, y), find_way(self.points, near, far, (x, y)))

    def update(self):
        """Publish one speed command, 10 times per second."""
        command = Twist()
        command.linear.x, command.angular.z = self.speeds()
        self.publisher.publish(command)


def main():
    """Run the node until Ctrl+C."""
    run(FollowNode)


if __name__ == '__main__':
    main()
