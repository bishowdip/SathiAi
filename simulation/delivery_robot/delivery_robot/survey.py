"""Drive once round the street, like a person with a joystick, so that SLAM Toolbox can draw the map."""
import math
import sys

from delivery_robot.common import clamp, heading, run, shortest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

ROUTE = [(4.3, 0), (6, 0), (6, 2.2), (6, 0), (12, 0), (12, 4.4), (6, 4.4), (6, 2.2), (6, 4.4), (0, 4.4), (0, 0), (0.4, 0)]


class Survey(Node):
    def __init__(self):
        super().__init__('survey')
        self.left = list(ROUTE)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_subscription(Odometry, '/sim/robot', self.on_robot, 10)

    def on_robot(self, msg):
        if not self.left:
            self.publisher.publish(Twist())
            print('SURVEY DONE', flush=True)
            sys.exit(0)
        p = msg.pose.pose
        dx, dy = self.left[0][0] - p.position.x, self.left[0][1] - p.position.y
        if math.hypot(dx, dy) < 0.12:
            self.left.pop(0)
            return
        error = shortest(math.atan2(dy, dx) - heading(p.orientation))
        go = Twist()
        go.linear.x = 0.3 if abs(error) < 0.35 else 0.0
        go.angular.z = clamp(1.8 * error, -0.7, 0.7)
        self.publisher.publish(go)


def main():
    run(Survey)
