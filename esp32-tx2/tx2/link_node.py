#!/usr/bin/env python3
"""
Carry messages between ROS 2 and the ESP32. TOPICS.md lists all topics.

    python3 link_node.py
    python3 link_node.py --ros-args -p port:=/dev/ttyUSB0

A sensor that is not wired or does not answer publishes nothing. The other
programs must take silence as "I don't know".
"""
import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sathi_link import CORNERS, Esp32Link, SIDES
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String


class LinkNode(Node):
    """Topics on one side, the USB cable on the other."""

    def __init__(self):
        super().__init__('esp32_link')
        self.link = Esp32Link(self.declare_parameter('port', '').value or None)
        self.link.on_message = self.on_message
        self.shown = None

        self.sonars = {side: self.create_publisher(Range, '/sonar/' + side, 10)
                       for side in SIDES}
        self.edges = {corner: self.create_publisher(Bool, '/edge/' + corner, 10)
                      for corner in CORNERS}
        self.bumper = self.create_publisher(Bool, '/bumper', 10)
        self.imu = self.create_publisher(Imu, '/imu', 10)
        self.unlocked = self.create_publisher(Bool, '/box/unlocked', 10)
        self.status = self.create_publisher(String, '/board/status', 10)

        # Each command goes to the ESP32 once, as it comes. If the commands end,
        # the ESP32 notices it and stops. Keep only the newest one
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 1)
        self.create_subscription(
            Bool, '/box/unlock', lambda msg: self.link.set_box(msg.data), 10)
        self.create_timer(0.01, self.update)

    def on_command(self, msg):
        """Send the wanted speed on to the ESP32."""
        self.link.drive(msg.linear.x, msg.angular.z)

    def update(self):
        """Read the cable, and log when something changes."""
        self.link.update()
        now = self.link.problem or 'ESP32: {}'.format(self.link.status)
        if now != self.shown:
            self.shown = now
            self.get_logger().info(now)

    def on_message(self, kind):
        """Publish what the ESP32 has just said."""
        link = self.link
        stamp = self.get_clock().now().to_msg()
        if kind == 'R':
            for side, metres in link.sonar.items():
                if metres is None:
                    continue
                msg = Range()
                msg.header.stamp = stamp
                msg.header.frame_id = 'sonar_' + side
                msg.radiation_type = Range.ULTRASOUND
                msg.field_of_view = math.radians(30)
                msg.min_range, msg.max_range = 0.02, 4.0
                msg.range = metres
                self.sonars[side].publish(msg)
        elif kind == 'E':
            for corner, no_floor in link.edges.items():
                if no_floor is not None:
                    self.edges[corner].publish(Bool(data=no_floor))
        elif kind == 'T' and link.bumper is not None:
            self.bumper.publish(Bool(data=link.bumper))
        elif kind == 'G':
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = 'imu_link'
            pull, turning = msg.linear_acceleration, msg.angular_velocity
            pull.x, pull.y, pull.z, turning.x, turning.y, turning.z = link.gyro
            msg.orientation_covariance[0] = -1.0        # it doesn't know its direction
            self.imu.publish(msg)
        elif kind == 'L' and link.box_open is not None:
            self.unlocked.publish(Bool(data=link.box_open))
        elif kind == 'P':
            self.status.publish(String(data=link.status))


def main():
    """Run the node until Ctrl+C."""
    rclpy.init()
    node = LinkNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.link.drive(0.0, 0.0)
        node.link.close('finished')


if __name__ == '__main__':
    main()
