"""
Read the owner's arm signals, and publish /robot/command.

One arm held out to the side means "stay". If the robot already waits, it
means "follow me". Both arms held out mean "take my photo".

It looks at the depth picture in which find_owner found the owner, at their
distance. An arm is something at shoulder height beside the body with nothing
under it. A wall or another person has something under it. Only the owner is
looked at.
"""
from collections import deque
import math

from companion_robot.common import rotation, run, seconds, turn_points
from companion_robot.find_owner import in_metres
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

ARM_HEIGHT = (1.20, 1.65)   # metres above the floor
UNDER = (0.60, 1.10)        # metres above the floor: empty under an arm
BESIDE = (0.45, 0.80)       # metres from the middle of the body
THICK = 0.40                # metres in front of or behind the body
ARM_AREA = 0.010            # square metres: a real arm shows about 0.025
EMPTY_AREA = 0.015          # square metres: more than this is not empty
HOLD = 1.0                  # seconds that a signal must be held
REST = 0.5                  # seconds with the arms down before the next one
GAP = 1.0                   # seconds without the owner: then it counts again from 0
WAITING = 20                # depth pictures to keep, while YOLO looks for the owner
STEP = 2                    # look at every second row and column


def arms_out(points, areas):
    """
    Return (left, right): whether something sticks out at each side.

    points is rows of (x away, y left, z up) in metres, measured from the
    owner's feet, and areas is the size in square metres that each point
    stands for. Left is left as the robot sees it.
    """
    x, y, z = points.T
    near = np.abs(x) < THICK
    result = []
    for side in (1, -1):
        beside = near & (side * y > BESIDE[0]) & (side * y < BESIDE[1])
        arm = areas[beside & (z > ARM_HEIGHT[0]) & (z < ARM_HEIGHT[1])].sum()
        under = areas[beside & (z > UNDER[0]) & (z < UNDER[1])].sum()
        result.append(bool(arm > ARM_AREA and under < EMPTY_AREA))
    return tuple(result)


def meaning(arms, state):
    """Return the command for the arms that are out, or None."""
    if all(arms):
        return 'photo'
    if any(arms):
        return 'follow' if state == 'IDLE' else 'stay'
    return None


class Gestures(Node):
    """Watch the owner's arms in every depth picture."""

    def __init__(self):
        super().__init__('gestures')
        self.bridge = CvBridge()
        self.camera = None          # how the camera is turned, and where
        self.info = None
        self.pictures = deque(maxlen=WAITING)
        self.state = 'IDLE'
        self.sign = (False, False)
        self.since = 0.0            # when this sign began
        self.time = -math.inf       # of the last picture that it looked at
        self.ready = True           # the arms were down since the last command

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(PoseStamped, '/owner/pose', self.on_owner, 10)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.create_subscription(
            CameraInfo, '/camera/info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/depth', self.on_depth, qos_profile_sensor_data)
        self.publisher = self.create_publisher(String, '/robot/command', 10)

    def on_state(self, msg):
        """Remember what the robot is doing."""
        self.state = msg.data

    def on_info(self, msg):
        """Remember how the camera sees, and where it is on the robot."""
        self.info = msg
        if self.camera is None:
            try:
                place = self.tf.lookup_transform('base_footprint', msg.header.frame_id, Time())
            except TransformException:
                return      # not known yet: try again with the next one
            t = place.transform.translation
            self.camera = (rotation(place.transform.rotation), np.array([t.x, t.y, t.z]))

    def on_depth(self, msg):
        """Keep the last pictures. It takes a moment until the owner is found in them."""
        self.pictures.append(msg)

    def on_owner(self, msg):
        """Look for arms in the picture in which the owner was found."""
        for picture in self.pictures:
            if picture.header.stamp == msg.header.stamp and self.camera is not None:
                self.look(picture, msg.pose.position.x, msg.pose.position.y)

    def look(self, picture, x, y):
        """Look for arms in one depth picture, with the owner at (x, y)."""
        depth = in_metres(self.bridge.imgmsg_to_cv2(picture)[::STEP, ::STEP])
        rows, columns = np.nonzero(np.isfinite(depth) & (depth > 0.1))
        away = depth[rows, columns]
        k = self.info.k
        # Every pixel becomes a point, seen from the robot
        points = np.stack([(columns * STEP - k[2]) / k[0], (rows * STEP - k[5]) / k[4],
                           np.ones(len(away))], 1) * away[:, None]
        turned, place = self.camera
        points = points @ turned.T + place
        # Now measure from the owner's feet, along the line from the robot
        points[:, :2] = turn_points(points[:, :2], np.arctan2(y, x))
        points[:, 0] -= np.hypot(x, y)
        self.notice(arms_out(points, (away * STEP) ** 2 / (k[0] * k[4])),
                    seconds(picture.header.stamp))

    def notice(self, sign, time):
        """Send a command when the same sign has been there long enough."""
        if sign != self.sign or time - self.time > GAP:
            self.sign, self.since = sign, time
        self.time = time
        held = time - self.since
        if not any(sign):
            self.ready = self.ready or held > REST
            return
        if self.ready and held > HOLD:
            self.ready = False
            command = meaning(sign, self.state)
            self.get_logger().info(f'I see the signal for "{command}"')
            self.publisher.publish(String(data=command))


def main():
    """Run the node until Ctrl+C."""
    run(Gestures)


if __name__ == '__main__':
    main()
