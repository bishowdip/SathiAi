"""
The People agent: finds people with the camera (YOLO), and asks the lidar how far away they are.

It publishes where they stand, as the robot sees them (x ahead, y left). It keeps no pictures.
"""
import math

import cv2
from delivery_robot.common import ROBOT, run, scan_points, SHARE
from delivery_robot.yolo import PersonDetector
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan

VIEW = 1.2          # radians: how wide the camera sees
MIN_SCORE = 0.35
FARTHEST = 5.0      # metres
WIDTH = 0.25, 0.9   # metres: no person looks narrower or wider than this


class PeopleNode(Node):
    def __init__(self):
        super().__init__('people_node')
        cv2.setNumThreads(2)
        self.yolo = PersonDetector(SHARE / 'models/yolov8n_person.onnx')
        self.points = np.empty((0, 2))
        self.people = self.create_publisher(PoseArray, '/people', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/camera/image', self.on_picture, newest)

    def on_scan(self, msg):
        self.points = scan_points(msg)

    def on_picture(self, msg):
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            picture = picture[..., ::-1]
        found = PoseArray()
        found.header.stamp, found.header.frame_id = msg.header.stamp, 'base_footprint'
        focus = msg.width / 2 / math.tan(VIEW / 2)
        seen = self.points - [ROBOT['camera_x'], 0.0]
        angles, far = np.arctan2(seen[:, 1], seen[:, 0]), np.hypot(seen[:, 0], seen[:, 1])
        for left, _, right, _, score in self.yolo.find(np.ascontiguousarray(picture)):
            if score < MIN_SCORE:
                continue
            a, b = (math.atan2(msg.width / 2 - x, focus) for x in (right, left))
            # Someone may stand behind a box, which the lidar can't see over. But who looks small is far away
            nearest, farthest = 0.0, FARTHEST
            if left > 2 and right < msg.width - 2:      # the picture shows the whole person
                nearest, farthest = WIDTH[0] / (b - a), min(WIDTH[1] / (b - a), FARTHEST)
            hits = far[(angles > a - 0.03) & (angles < b + 0.03) & (far > nearest) & (far < farthest)]
            if not hits.size:
                continue
            d, angle = float(np.percentile(hits, 10)), (a + b) / 2
            person = Pose()
            person.position.x = ROBOT['camera_x'] + d * math.cos(angle)
            person.position.y = d * math.sin(angle)
            person.orientation.w = 1.0
            found.poses.append(person)
        self.people.publish(found)


def main():
    run(PeopleNode)
