"""
Hold on to the owner's legs with the LiDAR, and publish /owner/legs.

The camera looks only ahead. When the owner goes round a corner, they leave
its picture until the robot gets to that corner too. The LiDAR sees all round.

It can't tell one person from another, so it never picks an owner. It holds on
to the one that the camera found, for 20 seconds at most, and only while they
are beside the picture, or so near that the camera sees just a part of them. If
the camera should see them and doesn't, it lets go.
"""
import math

from companion_robot.common import (
    distance, LASER_X, Places, run, scan_points, seconds, to_floor, to_robot)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

HOLD = 20.0         # seconds without the camera
VIEW = 0.4          # radians: nearer to straight ahead, the camera must see them
TOO_NEAR = 1.2      # metres: here it may miss them, because it sees only a part of them
MISSED = 0.5        # seconds: then the LiDAR helps
REACH = 0.55        # metres round the owner's likely place to look for legs
STRIDE = 0.65       # metres: two legs that are further apart belong to two people
ONE_LEG = 0.15      # metres: how much worse one leg alone is than two
GAP = 0.1           # metres between two points: here another leg begins
LEG = 0.05          # metres from the front of a leg to its middle
OWNER_SIZE = 0.7    # metres: what is further from the owner is furniture
CELL = 0.1          # metres: it remembers furniture in squares of this size
MEMORY = 30.0       # seconds
PAST = 0.15         # metres: it looks this far past a thing that has gone
OLD = 0.5           # seconds: an older guess is of no use


class Furniture:
    """The places on the floor where something stands that isn't the owner."""

    def __init__(self):
        self.cells = {}         # (column, row) -> when something was seen there

    def add(self, points, time):
        """Remember these points."""
        if len(self.cells) > 5000:
            self.cells = {cell: seen for cell, seen in self.cells.items()
                          if time - seen < MEMORY}
        for x, y in np.floor(points / CELL).astype(int).tolist():
            self.cells[x, y] = time

    def forget_gone(self, place, scan):
        """Forget what the LiDAR now sees past. It was a person, or someone moved it."""
        if not self.cells or len(scan.ranges) < 2:
            return
        cells = list(self.cells)
        x, y = to_robot(place, *(np.array(cells).T + 0.5) * CELL)
        x = x - LASER_X
        ray = np.round((np.arctan2(y, x) - scan.angle_min) / scan.angle_increment).astype(int)
        ranges = np.nan_to_num(np.array(scan.ranges), nan=0.0, posinf=np.inf)
        # The nearest thing in five neighbouring rays, because a square is wider than one
        nearest = np.min([ranges[(ray + i) % len(ranges)] for i in range(-2, 3)], 0)
        for i in np.nonzero(nearest > np.hypot(x, y) + PAST)[0].tolist():
            del self.cells[cells[i]]

    def has(self, point, time):
        """Return True if something stood here, or right beside it."""
        x, y = (math.floor(v / CELL) for v in point)
        return any(time - self.cells.get((x + i, y + j), -math.inf) < MEMORY
                   for i in (-1, 0, 1) for j in (-1, 0, 1))


def find_legs(points, guess, laser, furniture, time):
    """
    Return the (x, y) between the owner's legs, or None.

    points is what the LiDAR sees, in the order of its rays, and laser is where
    it stands, all on the floor. Of all the legs near the guess, it takes the
    two whose middle is nearest to it. While someone walks, each leg is up to
    0.25 m ahead of the body or behind it, so one leg alone is a poor guide.
    """
    near = points[np.hypot(points[:, 0] - guess[0], points[:, 1] - guess[1]) < REACH]
    near = np.array([point for point in near.tolist() if not furniture.has(point, time)])
    if len(near) < 2:
        return None
    gaps = np.nonzero(np.hypot(*np.diff(near, axis=0).T) > GAP)[0]
    legs = [leg.mean(0) for leg in np.split(near, gaps + 1)]
    best = None
    for i, one in enumerate(legs):
        for other in legs[i:]:
            if distance(one, other) < STRIDE:
                middle = (one + other) / 2
                cost = distance(middle, guess) + (ONE_LEG if other is one else 0.0)
                if best is None or cost < best[0]:
                    best = (cost, middle.tolist())
    x, y = best[1]
    away = distance((x, y), laser)
    return x + LEG * (x - laser[0]) / away, y + LEG * (y - laser[1]) / away


class FindLegs(Node):
    """Look for the owner's legs in every scan, while the camera can't see them."""

    def __init__(self):
        super().__init__('find_legs')
        self.places = Places()
        self.furniture = Furniture()
        self.seen = -math.inf       # when the camera last saw the owner
        self.guess = None           # where they probably are, on the floor
        self.guess_time = None
        self.state = None
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.create_subscription(Odometry, '/odom', self.places.add, 10)
        self.create_subscription(PoseStamped, '/owner/pose', self.on_pose, 10)
        self.create_subscription(PoseStamped, '/owner/predicted_pose', self.on_guess, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.publisher = self.create_publisher(PoseStamped, '/owner/legs', 10)

    def on_state(self, msg):
        """Start with an empty memory. Someone may have carried the robot while it waited."""
        if msg.data == 'FOLLOWING' and self.state == 'IDLE':
            self.furniture = Furniture()
        self.state = msg.data

    def on_pose(self, msg):
        """Remember when the camera saw the owner."""
        self.seen = seconds(msg.header.stamp)

    def on_guess(self, msg):
        """Remember where the owner probably is."""
        self.guess_time = seconds(msg.header.stamp)
        place = self.places.at(self.guess_time)
        if place is not None:
            self.guess = to_floor(place, msg.pose.position.x, msg.pose.position.y)

    def on_scan(self, msg):
        """Learn where the furniture is, and find the legs."""
        time = seconds(msg.header.stamp)
        place = self.places.at(time)
        if place is None or self.guess is None or abs(time - self.guess_time) > OLD:
            return
        points = np.array([to_floor(place, x, y) for x, y in scan_points(msg).tolist()])
        if not len(points):
            return
        far = np.hypot(points[:, 0] - self.guess[0], points[:, 1] - self.guess[1]) > OWNER_SIZE
        self.furniture.forget_gone(place, msg)
        self.furniture.add(points[far], time)
        x, y = to_robot(place, *self.guess)
        unseen = time - self.seen
        beside = abs(math.atan2(y, x)) > VIEW
        if unseen > HOLD or not (beside or unseen > MISSED and math.hypot(x, y) < TOO_NEAR):
            return
        legs = find_legs(points, self.guess, to_floor(place, LASER_X, 0.0), self.furniture, time)
        if legs is None:
            return
        answer = PoseStamped()
        answer.header.stamp = msg.header.stamp
        answer.header.frame_id = 'base_footprint'
        answer.pose.position.x, answer.pose.position.y = to_robot(place, *legs)
        answer.pose.orientation.w = 1.0
        self.publisher.publish(answer)


def main():
    """Run the node until Ctrl+C."""
    run(FindLegs)


if __name__ == '__main__':
    main()
