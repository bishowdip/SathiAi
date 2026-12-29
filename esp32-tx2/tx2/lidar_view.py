#!/usr/bin/env python3
"""
Try the lidar alone. It shows what the lidar sees: a line in the terminal, and a picture in the browser.

    ./robot.sh lidar

It needs no ESP32, no motors and no map.
"""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import sys
import threading
import time

PORT = 6081
PAGE = Path(__file__).with_name('lidar.html')
SILENT = 2.0            # seconds without a turn: something is wrong
SIDES = ('ahead', 'ahead on the left', 'on the left', 'behind on the left',
         'behind', 'behind on the right', 'on the right', 'ahead on the right')


def find_points(ranges, first_angle, step, nearest, farthest):
    """Return (x ahead, y left) in metres for each beam that met something."""
    points = []
    for number, away in enumerate(ranges):
        if nearest <= away <= farthest:         # a beam without an echo says inf or 0
            angle = first_angle + number * step
            points.append((round(away * math.cos(angle), 3), round(away * math.sin(angle), 3)))
    return points


def describe(points, beams, turns):
    """Return in one line what the last turn has seen."""
    if not points:
        return 'It turns, but it sees nothing. Is the film still on it?'
    x, y = min(points, key=lambda point: math.hypot(*point))
    side = SIDES[round(math.atan2(y, x) / (math.pi / 4)) % 8]
    return (f'{turns:.1f} turns a second, {len(points)} of {beams} beams see something. '
            f'Nearest: {math.hypot(x, y):.2f} m, {side}')


class View:
    """Keeps the newest turn of the lidar, and shows it to the browser."""

    def __init__(self, port=PORT):
        self.points, self.beams, self.times = [], 0, deque(maxlen=11)
        self.server = ThreadingHTTPServer(('0.0.0.0', port), type('Handler', (Handler,), {'view': self}))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def show(self, ranges, first_angle, step, nearest, farthest):
        """Take one turn of the lidar."""
        self.points = find_points(ranges, first_angle, step, nearest, farthest)
        self.beams = len(ranges)
        self.times.append(time.monotonic())

    def text(self):
        """Return in one line how the lidar is doing."""
        times = list(self.times)
        if not times or time.monotonic() - times[-1] > SILENT:
            return 'Nothing from the lidar. Does it turn? ./robot.sh log shows what its driver says.'
        turns = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
        return describe(self.points, self.beams, turns)


class Handler(BaseHTTPRequestHandler):
    view = None

    def do_GET(self):
        """Send the page, or the newest turn."""
        if self.path == '/':
            return self.reply('text/html; charset=utf-8', PAGE.read_bytes())
        if self.path == '/scan':
            return self.reply('application/json', json.dumps(
                {'text': self.view.text(), 'points': self.view.points}).encode())
        self.send_error(404)

    def reply(self, kind, body):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        pass


def main():
    """Listen to the lidar's driver until Ctrl+C."""
    import rclpy        # only here, so that the tests need no ROS
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    view, screen = View(), sys.stdout.isatty()
    rclpy.init()
    node = rclpy.create_node('lidar_view')
    node.create_subscription(LaserScan, '/scan', lambda scan: view.show(
        scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max), qos_profile_sensor_data)
    node.create_timer(1.0, lambda: print(
        ('\r\033[K' if screen else '') + view.text(), end='' if screen else '\n', flush=True))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        print()


if __name__ == '__main__':
    main()
