"""
Find the owner in the camera picture, and publish /owner/pose.

1. YOLO finds the people in the colour picture.
2. The depth picture shows where each person's body is, and how far away. Where
   two people overlap, each body belongs to one of them only.
3. The owner is the person with the right shirt, near their last position.

YOLO is sometimes unsure about a person for a moment. That's enough to keep
following the owner, but not to pick a new one.

At the start, the owner stands 1 to 2 m straight in front of the robot until
it has learned their shirt. To change owner, start the node again. /owner/image shows what it sees.

To see how it would do on a slower computer, let every picture take 0.4 seconds:
ros2 param set /find_owner look_time 0.4
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from companion_robot.common import (
    distance, Places, rotation, run, seconds, to_floor, to_robot)
from companion_robot.yolo import PersonDetector
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

SURE = 0.5              # 0 to 1: how sure YOLO must be to pick an owner
FIRST_LOOKS = 10        # pictures of the owner to learn their shirt from
FIRST_RANGE = 2.0       # metres: the owner must start closer than this
FIRST_ANGLE = 0.25      # radians: and this near to straight ahead
FIRST_PAUSE = 1.0       # seconds: start again if they are gone for longer
MAX_DIFFERENCE = 0.45   # 0 = same shirt colours, 1 = completely different
MAX_JUMP = 0.5          # metres the owner can seem to move between pictures
MAX_WALK = 1.5          # m/s: how far to look after losing them for a while
SHIRT = (1.10, 1.35)    # metres above the floor
BODY = (0.30, 0.60)     # the part of a person's box to look at, from the top
THICK = 0.30            # metres: a body is no deeper than this
MIDDLE = 0.10           # metres from the front of the body to its middle
# While YOLO is busy, only the newest picture waits. Older ones are thrown away
NEWEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def in_metres(depth):
    """Return a depth picture in metres. A RealSense gives millimetres."""
    return depth / 1000.0 if depth.dtype == np.uint16 else depth


def along_floor(depth, turned, k):
    """
    Turn a depth picture into metres ahead of the camera, along the floor.

    The camera looks up, so its own depth differs between a person's hips and
    head. Along the floor, the whole body is at one distance. turned says how
    the camera is turned, and k describes its lens.
    """
    rows = (np.arange(depth.shape[0]) - k[5]) / k[4]
    return in_metres(depth) * (turned[0, 2] + turned[0, 1] * rows)[:, None]


def find_body(ahead, box):
    """
    Return (distance, left, middle, right, row) of the body in a person's box.

    The distance is in metres and the rest in pixels. It returns None if the
    depth is missing. It looks below the shoulders, because an arm held out
    makes the box much wider than the body.
    """
    left, top, right, bottom = box[:4]
    height = bottom - top
    first, last = int(top + BODY[0] * height), math.ceil(top + BODY[1] * height)
    strip = ahead[first:last, int(left):math.ceil(right)]
    good = np.isfinite(strip) & (strip > 0.1)
    count = np.count_nonzero(good)
    if count < 10:
        return None
    # The person is the nearest large thing in the box. This takes the distance of a real
    # pixel: np.percentile could give one between a near tree and a far wall, where nothing is
    near = np.partition(strip[good], count // 5)[count // 5]
    body = good & (np.abs(strip - near) < THICK)
    columns = np.nonzero(body)[1] + int(left)
    edge, middle, other_edge = np.percentile(columns, (10, 50, 90))
    return float(np.median(strip[body])), edge, middle, other_edge, (first + last) / 2


def find_bodies(ahead, boxes):
    """
    Return the body in each person's box, or None where there is none.

    The box of someone who stands behind another person also shows an arm or a
    leg of the one in front. So the body that fills its own box best comes
    first. It is then cut out, and the next box can't have it any more.
    """
    bodies = [find_body(ahead, box) for box in boxes]
    filled = {i: (body[3] - body[1]) / (boxes[i][2] - boxes[i][0])
              for i, body in enumerate(bodies) if body is not None}
    rest = ahead.copy()
    for i in sorted(filled, key=filled.get, reverse=True):
        bodies[i] = find_body(rest, boxes[i])
        if bodies[i] is not None:
            part = rest[:, int(boxes[i][0]):math.ceil(boxes[i][2])]
            part[np.abs(part - bodies[i][0]) < THICK] = np.nan
    return bodies


def row_of(height, away, camera_height, tilt, focal, middle):
    """
    Return the picture row that shows this height above the floor.

    away is the distance along the floor, and tilt is how far the camera
    looks up, in radians. focal and middle describe the lens, in pixels.
    """
    angle = math.atan2(height - camera_height, away) - tilt
    return middle - focal * math.tan(angle)


def shirt_colours(picture, person=None):
    """
    Return how much of each colour there is, ignoring light and shade.

    person marks the pixels to look at. None means all.
    """
    hsv = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV)
    colours = cv2.calcHist([hsv], [0, 1], person, [18, 8], [0, 180, 0, 256])
    colours = cv2.GaussianBlur(colours, (3, 3), 0)
    return colours / max(float(colours.sum()), 1.0)


def difference(colours, others):
    """Return 0 for the same colours, up to 1 for completely different."""
    return cv2.compareHist(colours, others, cv2.HISTCMP_BHATTACHARYYA)


def may_be_first_owner(x, y):
    """Return True for someone close to the robot and straight ahead."""
    return (math.hypot(x, y) < FIRST_RANGE
            and abs(math.atan2(y, x)) < FIRST_ANGLE)


def choose_owner(people, last, gone):
    """
    Return the number of the owner in the list, or None.

    people is [(x, y, shirt difference)], last is the owner's last (x, y),
    and gone is how many seconds ago that was. The difference is None if the shirt
    is out of the picture: then only someone who hardly moved can be the owner.
    """
    best = None
    for i, (x, y, unlike) in enumerate(people):
        moved = distance((x, y), last)
        if unlike is None:
            fits = moved < MAX_JUMP and gone < 1.0
        else:
            fits = (unlike < MAX_DIFFERENCE
                    and moved < MAX_JUMP + MAX_WALK * gone)
        if fits:
            if best is None or moved < best[0]:
                best = (moved, i)
    return None if best is None else best[1]


class FindOwner(Node):
    """Look for the owner in every picture."""

    def __init__(self):
        super().__init__('find_owner')
        share = get_package_share_directory('companion_robot')
        self.detector = PersonDetector(
            os.path.join(share, 'models', 'yolov8n_person.onnx'))
        self.bridge = CvBridge()
        self.first_looks = []
        self.owner_colours = None
        self.last = None            # (x, y) of the owner on the floor
        self.places = Places()      # of the robot
        self.last_time = None
        self.in_view = None
        self.camera = None          # how the camera is turned, and where
        self.waiting = None         # the newest picture, its depth and its lens
        self.declare_parameter('look_time', 0.0)

        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pose = self.create_publisher(PoseStamped, '/owner/pose', 10)
        self.image = self.create_publisher(Image, '/owner/image', 1)
        topics = [Subscriber(self, kind, name, qos_profile=NEWEST)
                  for kind, name in ((Image, '/camera/image'),
                                     (Image, '/camera/depth'),
                                     (CameraInfo, '/camera/info'))]
        self.together = TimeSynchronizer(topics, 5)
        self.together.registerCallback(self.on_pictures)
        self.get_logger().info('stand 1 to 2 m in front of me, please')

    def on_pictures(self, *pictures):
        """Keep the newest picture, with its depth and its lens."""
        if self.waiting is None or not self.get_parameter('look_time').value:
            self.waiting = pictures
        self.look_at_newest()

    def on_odom(self, msg):
        """Remember where the robot is."""
        self.places.add(msg)
        self.look_at_newest()

    def look_at_newest(self):
        """Look at the waiting picture, once it's known where the robot stood then."""
        if self.waiting is None:
            return
        end = seconds(self.waiting[0].header.stamp) + self.get_parameter('look_time').value
        if self.places.known(end):
            pictures, self.waiting = self.waiting, None
            self.look(*pictures)

    def look(self, image, depth_image, info):
        """Find the owner in one picture."""
        if self.camera is None and not self.find_camera(info.header.frame_id):
            return
        time = seconds(image.header.stamp)
        robot = self.places.at(time) or (0.0, 0.0, 0.0)
        picture = self.bridge.imgmsg_to_cv2(image, 'bgr8').copy()
        ahead = along_floor(self.bridge.imgmsg_to_cv2(depth_image), self.camera[0], info.k)
        people = []         # (x, y on the floor, shirt colours, box)
        boxes = self.detector.find(picture)
        for box, body in zip(boxes, find_bodies(ahead, boxes)):
            if body is not None:
                shirt = self.shirt_of(body, picture, ahead, info)
                people.append(to_floor(robot, *self.place_of(body, info)) + (shirt, box))

        if self.owner_colours is None:
            owner = self.learn_owner(people, robot, time)
        else:
            owner = self.recognise_owner(people, time)
        if owner is not None:
            self.last = people[owner][:2]
            self.last_time = time
            if self.owner_colours is not None:
                self.publish_pose(*to_robot(robot, *self.last), image.header.stamp)
        self.report(owner is not None)
        self.publish_image(picture, people, robot, owner, image.header)

    def find_camera(self, frame):
        """Ask the robot model where the camera is. Return True if known."""
        try:
            place = self.tf.lookup_transform('base_footprint', frame, Time())
        except TransformException as error:
            self.get_logger().warn(str(error), throttle_duration_sec=5.0)
            return False
        t = place.transform.translation
        self.camera = (rotation(place.transform.rotation), np.array([t.x, t.y, t.z]))
        return True

    def place_of(self, body, info):
        """Return a person's (x ahead, y left) in metres from the robot."""
        away, _, middle, _, row = body
        turned, camera = self.camera
        # The line of sight through this pixel, as far as the middle of the body
        sight = turned @ np.array([(middle - info.k[2]) / info.k[0],
                                   (row - info.k[5]) / info.k[4], 1.0])
        x, y, _ = camera + sight * (away + MIDDLE) / sight[0]
        return float(x), float(y)

    def shirt_of(self, body, picture, ahead, info):
        """Return the colours of a person's shirt, or None if out of view."""
        turned, camera = self.camera
        top, bottom = (
            row_of(height, body[0], camera[2], math.asin(turned[2, 2]),
                   info.k[4], info.k[5]) for height in reversed(SHIRT))
        top, bottom = max(0, round(top)), min(picture.shape[0], round(bottom))
        left, right = int(body[1]), math.ceil(body[3])
        if bottom - top < 3 or right - left < 3:
            return None
        # Only this person: not what is behind them, nor an arm in front
        person = np.abs(ahead[top:bottom, left:right] - body[0]) < THICK
        if np.count_nonzero(person) < 10:
            return None
        return shirt_colours(picture[top:bottom, left:right], person.astype(np.uint8))

    def learn_owner(self, people, robot, time):
        """Learn the shirt of the person who stands in front of the robot."""
        if self.first_looks and time - self.last_time > FIRST_PAUSE:
            self.first_looks = []       # they left
        near = [(distance((x, y), robot), i)
                for i, (x, y, shirt, box) in enumerate(people)
                if box[4] > SURE and shirt is not None
                and may_be_first_owner(*to_robot(robot, x, y))]
        if not near:
            return None
        owner = min(near)[1]
        place, shirt = people[owner][:2], people[owner][2]
        if self.first_looks and (
                distance(place, self.last) > MAX_JUMP
                or difference(shirt, self.first_looks[-1]) > MAX_DIFFERENCE):
            self.first_looks = []       # someone else: start again
        self.first_looks.append(shirt)
        if len(self.first_looks) == FIRST_LOOKS:
            self.owner_colours = np.mean(self.first_looks, 0)
            self.get_logger().info('I know my owner now')
        return owner

    def recognise_owner(self, people, time):
        """Return the owner's number in the list, or None."""
        return choose_owner(
            [(x, y, None if shirt is None
              else difference(shirt, self.owner_colours))
             for x, y, shirt, _ in people],
            self.last, max(0.0, time - self.last_time))

    def publish_pose(self, x, y, stamp):
        """Tell the other nodes where the owner is."""
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_footprint'
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.w = 1.0
        self.pose.publish(msg)

    def report(self, in_view):
        """Say when the owner comes into view or leaves it."""
        if self.owner_colours is not None and in_view != self.in_view:
            self.in_view = in_view
            self.get_logger().info(
                'owner in view' if in_view else "can't see my owner")

    def publish_image(self, picture, people, robot, owner, header):
        """Publish the picture with a box round each person."""
        if self.image.get_subscription_count() == 0:
            return
        for i, (x, y, _, box) in enumerate(people):
            colour = (60, 200, 60) if i == owner else (150, 150, 150)
            name = 'owner' if i == owner else 'other'
            left, top, right, bottom = (int(v) for v in box[:4])
            cv2.rectangle(picture, (left, top), (right, bottom), colour, 2)
            cv2.putText(picture, f'{name} {distance((x, y), robot):.1f} m',
                        (left + 3, top + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        colour, 1, cv2.LINE_AA)
        msg = self.bridge.cv2_to_imgmsg(picture, 'bgr8')
        msg.header = header
        self.image.publish(msg)


def main():
    """Run the node until Ctrl+C."""
    run(FindOwner)


if __name__ == '__main__':
    main()
