"""
Smooth the owner's position, and work out where they are right now.

A picture is about 0.1 seconds old when YOLO has finished with it. A Kalman
filter learns how fast the owner walks, and fills that gap. It works with
places on the floor, so the robot's own turning doesn't confuse it. It learns
from the camera, and from the LiDAR while that holds on to the owner's legs.

It goes on guessing for 0.8 seconds after the owner disappears. Then it stops.
"""
from companion_robot.common import distance, Places, run, seconds, to_floor, to_robot
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node

KEEP = 0.8          # seconds to go on after the last sighting
SEEN_ERROR = 0.08   # metres: how wrong one sighting of the camera may be
LEGS_ERROR = 0.25   # metres: the same for the LiDAR, which sees only the swinging legs
CHANGE = 1.0        # m/s per second: how quickly a person changes speed
RESTART = 1.0       # metres: further off than this, forget the old speed
LONG_AGO = 2.0      # seconds: the same after this long without a sighting


class OwnerFilter:
    """A Kalman filter for a person who walks at a steady speed."""

    def __init__(self):
        self.state = None       # x, y, speed along x, speed along y
        self.doubt = None       # how unsure it is of each, as a 4 x 4 matrix
        self.time = None

    def seen(self, x, y, time, error=SEEN_ERROR):
        """Learn from one sighting. error is how wrong it may be, in metres."""
        if self.state is not None and time <= self.time:
            return
        if (self.state is None or time - self.time > LONG_AGO
                or distance(self.at(time), (x, y)) > RESTART):
            self.state = np.array([x, y, 0.0, 0.0])
            self.doubt = np.diag([error ** 2, error ** 2, 1.0, 1.0])
            self.time = time
            return
        # First move everything on to the time of the picture
        step = time - self.time
        move = np.eye(4)
        move[0, 2] = move[1, 3] = step
        push = np.array([[step ** 2 / 2, 0], [0, step ** 2 / 2], [step, 0], [0, step]])
        self.state = move @ self.state
        self.doubt = move @ self.doubt @ move.T + push @ push.T * CHANGE ** 2
        # Then believe the sighting as much as its error allows
        trust = self.doubt[:, :2] @ np.linalg.inv(
            self.doubt[:2, :2] + np.eye(2) * error ** 2)
        self.state = self.state + trust @ (np.array([x, y]) - self.state[:2])
        self.doubt = self.doubt - trust @ self.doubt[:2]
        self.time = time

    def at(self, time):
        """Return where the person probably is at this time."""
        step = time - self.time
        return (float(self.state[0] + self.state[2] * step),
                float(self.state[1] + self.state[3] * step))


class PredictOwner(Node):
    """Publish the owner's likely position, 20 times per second."""

    def __init__(self):
        super().__init__('predict_owner')
        self.places = Places()
        self.filter = OwnerFilter()
        self.create_subscription(Odometry, '/odom', self.places.add, 10)
        self.create_subscription(PoseStamped, '/owner/pose', self.on_pose, 10)
        self.create_subscription(
            PoseStamped, '/owner/legs', lambda msg: self.on_pose(msg, LEGS_ERROR), 10)
        self.publisher = self.create_publisher(PoseStamped, '/owner/predicted_pose', 10)
        self.create_timer(0.05, self.update)

    def on_pose(self, msg, error=SEEN_ERROR):
        """Put a sighting on the floor, where the robot was at that moment."""
        time = seconds(msg.header.stamp)
        place = self.places.at(time)
        if place is not None:
            self.filter.seen(
                *to_floor(place, msg.pose.position.x, msg.pose.position.y), time, error)

    def update(self):
        """Publish where the owner is now, seen from where the robot is now."""
        now = self.get_clock().now()
        time = now.nanoseconds / 1e9
        if self.filter.time is None or time - self.filter.time > KEEP:
            return
        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.pose.position.x, msg.pose.position.y = to_robot(
            self.places.at(time), *self.filter.at(time))
        msg.pose.orientation.w = 1.0
        self.publisher.publish(msg)


def main():
    """Run the node until Ctrl+C."""
    run(PredictOwner)


if __name__ == '__main__':
    main()
