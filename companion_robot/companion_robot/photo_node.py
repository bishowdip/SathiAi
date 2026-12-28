"""
Take a photo of the owner while the robot is in PHOTO_MODE.

1. The two servos point the photo camera at the owner.
2. YOLO finds the owner in the large picture, and the aim is corrected.
3. When the owner stands still, it counts down with three beeps.
4. It saves the picture in ~/sathi_data/photos.

/photo/status says what it waits for, and /photo/saved gives the file.
Meanwhile the follow node backs away, so that the whole owner fits. If there
is no room behind the robot, it beeps twice: step back, please.
"""
from collections import deque
from datetime import datetime
import math
import os

from ament_index_python.packages import get_package_share_directory
from companion_robot.common import clamp, distance, run, seconds
from companion_robot.yolo import PersonDetector
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String, UInt8

LENS = (0.065, 0.122, 0.224)    # metres: where the photo camera sits
VIEW = 1.2              # radians that it sees across. Measure the real webcam
MAX_PAN = 1.39          # radians: what the servos can do
MAX_TILT = 0.43
CHEST = 1.2             # metres above the floor, for the first aim
HEADROOM = 0.07         # part of the picture to leave free above the head
CLOSE_ENOUGH = 0.05     # radians that the aim may be off
STILL = 0.10            # metres that the owner may move
STILL_TIME = 1.0        # seconds without moving before the countdown
OLD = 2.0               # seconds: an older place of the owner is of no use
COUNTDOWN = 3           # beeps, one per second
STEP_BACK = 'step back, please'


def aim_at(x, y, height):
    """Return the (pan, tilt) that point the camera at a place, in radians."""
    dx, dy = x - LENS[0], y - LENS[1]
    return (clamp(math.atan2(dy, dx), -MAX_PAN, MAX_PAN),
            clamp(-math.atan2(height - LENS[2], math.hypot(dx, dy)), -MAX_TILT, MAX_TILT))


def correction(box, width, height):
    """
    Return how much further to turn (pan, tilt), in radians.

    It puts the person in the middle. If they don't fit, the head goes near
    the top. Tilting down is positive.
    """
    left, top, right, bottom = box[:4]
    focal = width / 2 / math.tan(VIEW / 2)
    pan = -math.atan(((left + right) / 2 - width / 2) / focal)
    if bottom > height - 3:
        too_low = top - HEADROOM * height
    else:
        too_low = (top + bottom) / 2 - height / 2
    return pan, math.atan(too_low / focal)


def owner_box(boxes, column, width):
    """Return the box nearest to where the owner must be, or None."""
    def off(box):
        return abs((box[0] + box[2]) / 2 - column)
    best = min(boxes, key=off, default=None)
    return best if best is not None and off(best) < 0.25 * width else None


class PhotoNode(Node):
    """Aim, wait, count down and save."""

    def __init__(self):
        super().__init__('photo_node')
        folder = self.declare_parameter('folder', '~/sathi_data').value
        self.folder = os.path.join(os.path.expanduser(folder), 'photos')
        self.detector = PersonDetector(os.path.join(
            get_package_share_directory('companion_robot'), 'models', 'yolov8n_person.onnx'))
        self.bridge = CvBridge()
        self.pictures = None        # the camera, only while it takes a photo
        self.owner = deque(maxlen=20)   # (x, y, time)
        self.pan = self.tilt = 0.0
        self.beeps = 0
        self.last_beep = None
        self.said = None

        self.create_subscription(PoseStamped, '/owner/pose', self.on_owner, 10)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.pan_servo = self.create_publisher(Float64, '/photo_camera/pan', 10)
        self.tilt_servo = self.create_publisher(Float64, '/photo_camera/tilt', 10)
        self.beeper = self.create_publisher(UInt8, '/beep', 10)
        self.status = self.create_publisher(String, '/photo/status', 10)
        self.saved = self.create_publisher(String, '/photo/saved', 10)

    def on_owner(self, msg):
        """Remember where the owner was in the last 2 seconds."""
        self.owner.append((msg.pose.position.x, msg.pose.position.y,
                           seconds(msg.header.stamp)))

    def on_state(self, msg):
        """Switch the photo camera on in PHOTO_MODE, and off after it."""
        if msg.data == 'PHOTO_MODE' and self.pictures is None and self.owner:
            self.beeps = 0
            self.turn(*aim_at(*self.owner[-1][:2], CHEST))
            self.pictures = self.create_subscription(
                Image, '/photo_camera/image', self.on_picture, 1)
        elif msg.data != 'PHOTO_MODE' and self.pictures is not None:
            self.destroy_subscription(self.pictures)
            self.pictures = None
            self.turn(0.0, 0.0)
            self.say('')

    def turn(self, pan, tilt):
        """Send the servos to these angles."""
        self.pan, self.tilt = clamp(pan, -MAX_PAN, MAX_PAN), clamp(tilt, -MAX_TILT, MAX_TILT)
        self.pan_servo.publish(Float64(data=self.pan))
        self.tilt_servo.publish(Float64(data=self.tilt))

    def say(self, text):
        """Publish what it waits for."""
        if text != self.said:
            self.said = text
            self.status.publish(String(data=text))
            if text:
                self.get_logger().info('photo: ' + text)
            if text == STEP_BACK:
                self.beeper.publish(UInt8(data=2))

    def on_picture(self, msg):
        """Do the next step with one picture."""
        picture = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        time = seconds(msg.header.stamp)
        ready = self.frame(picture, time)
        if ready and self.stands_still(time):
            self.count_down(picture, time)
        else:
            if ready:
                self.say('hold still')
            self.beeps = 0

    def frame(self, picture, time):
        """Correct the aim. Return True when the owner is well placed."""
        height, width = picture.shape[:2]
        x, y, _ = self.owner[-1]
        pan, tilt = aim_at(x, y, CHEST)
        column = width / 2 * (1 - math.tan(clamp(pan - self.pan, -1.0, 1.0)) / math.tan(VIEW / 2))
        box = owner_box(self.detector.find(picture), column, width)
        if box is None:
            self.say('looking for you')
            self.turn(pan, tilt)
            return False
        more_pan, more_tilt = correction(box, width, height)
        self.turn(self.pan + 0.5 * more_pan, self.tilt + 0.5 * more_tilt)
        if box[1] < 0.01 * height and self.tilt <= -MAX_TILT and self.stands_still(time):
            self.say(STEP_BACK)
            return False
        at_its_end = abs(self.tilt) >= MAX_TILT and box[1] >= 0.01 * height
        return abs(more_pan) < CLOSE_ENOUGH and (abs(more_tilt) < CLOSE_ENOUGH or at_its_end)

    def stands_still(self, time):
        """Return True if the owner hardly moved in the last second that they were seen."""
        newest = self.owner[-1]
        if time - newest[2] > OLD:
            return False
        for place in reversed(self.owner):
            if distance(place, newest) > STILL:
                return False
            if newest[2] - place[2] > 0.9 * STILL_TIME:
                return True
        return False

    def count_down(self, picture, time):
        """Beep once per second, and then save the picture."""
        if self.beeps and time - self.last_beep < 1.0:
            return
        if self.beeps < COUNTDOWN:
            self.say(str(COUNTDOWN - self.beeps))
            self.beeps += 1
            self.last_beep = time
            self.beeper.publish(UInt8(data=1))
            return
        self.beeps = 0
        os.makedirs(self.folder, exist_ok=True)
        path = os.path.join(self.folder, datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '.jpg')
        if cv2.imwrite(path, picture):
            self.get_logger().info('saved ' + path)
            self.saved.publish(String(data=path))
            self.say('saved')
        else:
            self.say("can't save the photo")


def main():
    """Run the node until Ctrl+C."""
    run(PhotoNode)


if __name__ == '__main__':
    main()
