"""
Stand in for the camera and YOLO. In simulation only.

Gazebo tells it where the owner really is. It publishes /owner/pose only
while the owner is inside the camera's view. It doesn't notice when
furniture hides the owner, and never picks the wrong person: a real one can.
"""
import math

from companion_robot.common import heading, run, to_robot
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

HALF_VIEW = math.radians(34)    # RealSense D435 colour: about 69 degrees wide
NEAR = 0.3                      # metres
FAR = 6.0                       # metres


def seen_from(robot, owner):
    """
    Return the owner's (x ahead, y left), or None if out of view.

    robot is (x, y, direction) and owner is (x, y), both on the floor.
    """
    x, y = to_robot(robot, *owner)
    if not NEAR < math.hypot(x, y) < FAR or abs(math.atan2(y, x)) > HALF_VIEW:
        return None
    return x, y


class PretendCamera(Node):
    """Publish the owner's position as the robot would see it."""

    def __init__(self):
        super().__init__('pretend_camera')
        self.robot = None
        self.owner = None
        self.create_subscription(Odometry, '/sim/robot', self.on_robot, 10)
        self.create_subscription(Odometry, '/sim/owner', self.on_owner, 10)
        self.publisher = self.create_publisher(PoseStamped, '/owner/pose', 10)
        self.create_timer(0.1, self.update)

    def on_robot(self, msg):
        """Remember where the robot is."""
        pose = msg.pose.pose
        self.robot = (pose.position.x, pose.position.y, heading(pose.orientation))

    def on_owner(self, msg):
        """Remember where the owner is."""
        self.owner = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def update(self):
        """Publish the owner's position, if the camera could see them."""
        if self.robot is None or self.owner is None:
            return
        seen = seen_from(self.robot, self.owner)
        if seen is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.pose.position.x, msg.pose.position.y = seen
        msg.pose.orientation.w = 1.0
        self.publisher.publish(msg)


def main():
    """Run the node until Ctrl+C."""
    run(PretendCamera)


if __name__ == '__main__':
    main()
