#!/usr/bin/env python3
"""
Try the camera, and the program that looks for people in its picture.

    ./robot.sh camera

The browser shows the live picture with a box around each person. With the lidar plugged in, it also
says how far away they are. It saves nothing, and only the whole link opens the picture.
"""
from collections import deque
import hmac
from http.server import ThreadingHTTPServer
import math
from pathlib import Path
import sys
import threading
import time

from camera import SILENT, START
import cv2
import lidar_view

PORT = 6081
PAGE = Path(__file__).with_name('camera.html')
ORANGE = (12, 130, 232)


def describe(people, rate, lidar):
    """Return in one line what the last picture shows. people is a list of (box, score, metres or None)."""
    start = f'{rate:.1f} pictures a second. '
    if not people:
        return start + 'Nobody in sight.'
    count = '1 person' if len(people) == 1 else f'{len(people)} people'
    if not lidar:
        return start + count + '. Without the lidar it can not say how far away.'
    far = [f'{metres:.1f} m' if metres is not None else 'the lidar sees nothing there' for _, _, metres in people]
    return start + count + ': ' + ', '.join(far)


class Page:
    """Shows the newest picture to a browser that knows the key."""

    def __init__(self, key, port=PORT):
        self.key, self.picture, self.times = key, b'', deque(maxlen=11)
        self.line, self.good_until = 'Waiting for the camera', time.monotonic() + START
        self.server = ThreadingHTTPServer(('0.0.0.0', port), type('Handler', (Handler,), {'page': self}))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def show(self, picture, people, lidar):
        """Take one picture, and draw a box around each person."""
        for (left, top, right, bottom), score, metres in people:
            corner = int(left), int(top)
            cv2.rectangle(picture, corner, (int(right), int(bottom)), ORANGE, 2)
            text = f'{100 * score:.0f} %' + (f', {metres:.1f} m' if metres is not None else '')
            cv2.putText(picture, text, (corner[0] + 5, corner[1] + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, ORANGE, 2)
        self.picture = cv2.imencode('.jpg', picture)[1].tobytes()
        self.times.append(time.monotonic())
        spent = self.times[-1] - self.times[0]
        self.line = describe(people, (len(self.times) - 1) / spent if spent else 0.0, lidar)
        self.good_until = self.times[-1] + SILENT

    def text(self):
        """Return in one line how the camera is doing."""
        if time.monotonic() > self.good_until:
            return 'No picture from the camera. The file ~/sathi/camera.txt says why.'
        return self.line


class Handler(lidar_view.Handler):
    page = None

    def do_GET(self):
        """Send the page, the newest picture or the line about it, but only with the key."""
        key, _, wish = self.path[1:].partition('/')
        if not key or not hmac.compare_digest(key.encode(), self.page.key.encode()):
            return self.send_error(404)
        wish = wish.partition('?')[0]
        if wish == '':
            return self.reply('text/html; charset=utf-8', PAGE.read_bytes())
        if wish == 'text':
            return self.reply('text/plain; charset=utf-8', self.page.text().encode())
        if wish == 'picture' and self.page.picture:
            return self.reply('image/jpeg', self.page.picture)
        self.send_error(404)


def main():
    """Look for people until Ctrl+C, and show it."""
    from camera_node import CameraNode      # only here, so that the tests need no ROS
    from delivery_robot.common import ROBOT, run
    from delivery_robot.people_node import MIN_SCORE, VIEW
    from geometry_msgs.msg import PoseArray
    screen = sys.stdout.isatty()

    class Shown(CameraNode):
        """The robot's own People agent, but it also shows what it sees."""

        def __init__(self):
            super().__init__()
            self.page, self.seen, self.find = Page(sys.argv[1]), None, self.yolo.find
            self.yolo.find = self.remember
            self.create_subscription(PoseArray, '/people', self.on_people, 10)
            self.create_timer(1.0, lambda: print(
                ('\r\033[K' if screen else '') + self.page.text(), end='' if screen else '\n', flush=True))

        def remember(self, picture):
            self.seen = picture, self.find(picture)
            return self.seen[1]

        def on_people(self, msg):
            """Show the picture. The distances come from the message, as the driving program gets them."""
            picture, boxes = self.seen
            focus, middle, places = picture.shape[1] / 2 / math.tan(VIEW / 2), picture.shape[1] / 2, []
            for p in msg.poses:
                x, y = p.position.x - ROBOT['camera_x'], p.position.y
                places.append((middle - focus * y / x, math.hypot(x, y)))
            people = [((left, top, right, bottom), score,
                       next((metres for column, metres in places if left <= column <= right), None))
                      for left, top, right, bottom, score in boxes if score >= MIN_SCORE]
            self.page.show(picture.copy(), people, len(self.points) > 0)

    run(Shown)
    print()


if __name__ == '__main__':
    main()
