"""
Show the robot on a web page, with buttons to control it.

Open http://localhost:6081 in a browser. The page itself is web/index.html.

Anyone on the same network can open the page and press the buttons, so only
use it on a network that you trust.
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
import os
from queue import Empty, Queue
from socketserver import ThreadingMixIn
import threading
import time

from ament_index_python.packages import get_package_share_directory
from companion_robot.common import heading, run, scan_points
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Image, LaserScan, NavSatFix, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SIDES = ('left', 'front', 'right')
COMMANDS = ('follow', 'stay', 'photo', 'stop', 'reset')
PROGRAMS = {'safety_node', 'journey_log', 'find_owner', 'find_legs', 'predict_owner',
            'gestures', 'decision_node', 'photo_node', 'follow_node'}
OLD = 1.5           # seconds: don't show something older than this
MAX_TRACK = 300     # GPS places to send to the page


def number(value, digits=2):
    """Return a rounded number, or None for one that a browser can't read, such as NaN."""
    return round(value, digits) if math.isfinite(value) else None


class Server(ThreadingMixIn, HTTPServer):
    """Answers several browsers at the same time."""

    daemon_threads = True
    allow_reuse_address = True


def make_handler(node):
    """Return the class that answers a browser with this node's data."""
    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *args):
            """Keep the terminal quiet."""

        def reply(self, data, kind, code=200):
            """Send one answer."""
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            """Send the page, the data, the live picture or a photo."""
            path = self.path.split('?')[0]
            if path == '/':
                self.reply(node.page, 'text/html; charset=utf-8')
            elif path == '/status.json':
                self.reply(json.dumps(node.status()).encode(), 'application/json')
            elif path == '/picture.jpg':
                picture = node.picture()
                self.reply(picture or b'', 'image/jpeg', 200 if picture else 404)
            elif path.startswith('/photos/') and path[8:] in node.photos():
                with open(os.path.join(node.folder, path[8:]), 'rb') as file:
                    self.reply(file.read(), 'image/jpeg')
            else:
                self.reply(b'not found', 'text/plain', 404)

        def do_POST(self):
            """Take a command. Only our own page can send this extra header."""
            word = self.path[len('/command/'):]
            if (self.headers.get('X-Sathi') and self.path.startswith('/command/')
                    and word in COMMANDS):
                node.ask(word)
                self.reply(b'ok', 'text/plain')
            else:
                self.reply(b'not allowed', 'text/plain', 403)

    return Handler


class WebPage(Node):
    """Collects what the robot publishes, and serves the page."""

    def __init__(self):
        super().__init__('web_page')
        folder = self.declare_parameter('folder', '~/sathi_data').value
        port = self.declare_parameter('port', 6081).value
        self.folder = os.path.join(os.path.expanduser(folder), 'photos')
        page = os.path.join(get_package_share_directory('companion_robot'), 'web', 'index.html')
        with open(page, 'rb') as file:
            self.page = file.read()
        self.bridge = CvBridge()
        self.data = {}          # name -> (value, when it came)
        self.programs = set()   # those that ran at some time
        self.ended = []         # and those that don't run any more
        self.image = None       # (the last picture, when it came)
        self.track = []
        self.events = []

        for name, topic in (('state', '/robot/state'), ('safety', '/safety/status'),
                            ('board', '/board/status'), ('photo', '/photo/status')):
            self.listen(String, topic, name, lambda msg: msg.data)
        for name, topic in (('stopped', '/safety/stopped'), ('bumper', '/bumper'),
                            ('estop', '/estop')):
            self.listen(Bool, topic, name, lambda msg: msg.data)
        for corner in CORNERS:
            self.listen(Bool, '/edge/' + corner, corner, lambda msg: msg.data)
        for side in SIDES:
            self.listen(Range, '/sonar/' + side, 'sonar_' + side,
                        lambda msg: number(msg.range))
        self.listen(BatteryState, '/battery', 'battery',
                    lambda msg: [number(msg.voltage), number(100 * msg.percentage, None)])
        self.listen(LaserScan, '/scan', 'scan',
                    lambda msg: scan_points(msg)[::2].round(2).tolist())
        for name, topic in (('owner', '/owner/pose'), ('guess', '/owner/predicted_pose')):
            self.listen(PoseStamped, topic, name, lambda msg: [
                number(msg.pose.position.x), number(msg.pose.position.y)])
        self.listen(Odometry, '/odom', 'odom', lambda msg: [
            number(msg.pose.pose.position.x), number(msg.pose.pose.position.y),
            number(heading(msg.pose.pose.orientation), 3), number(msg.twist.twist.linear.x)])
        self.create_subscription(
            NavSatFix, '/gps/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Image, '/owner/image', self.on_image, 1)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.create_timer(1.0, self.look_for_programs)

        self.command = self.create_publisher(String, '/robot/command', 10)
        self.triggers = {'stop': self.create_client(Trigger, '/stop'),
                         'reset': self.create_client(Trigger, '/reset_stop')}
        self.asked = Queue()
        self.wake = self.create_guard_condition(self.do_commands)

        server = Server(('', port), make_handler(self))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f'open http://localhost:{port} in a browser')

    def listen(self, kind, topic, name, simplify):
        """Keep the last value of a topic, in a simple form."""
        def remember(msg):
            self.data[name] = (simplify(msg), time.monotonic())
        self.create_subscription(kind, topic, remember, qos_profile_sensor_data)

    def on_state(self, msg):
        """Keep a list of the last changes."""
        if not self.events or self.events[-1][1] != msg.data:
            self.events = self.events[-7:] + [[time.strftime('%H:%M:%S'), msg.data]]

    def on_fix(self, msg):
        """Keep the track of this run."""
        if msg.status.status >= 0 and math.isfinite(msg.latitude + msg.longitude):
            self.track.append([round(msg.latitude, 7), round(msg.longitude, 7)])

    def on_image(self, msg):
        """Keep the last picture."""
        self.image = (msg, time.monotonic())

    def look_for_programs(self):
        """Notice when one of the robot's programs has ended."""
        running = PROGRAMS & set(self.get_node_names())
        self.programs |= running
        self.ended = sorted(self.programs - running)

    def picture(self):
        """Return the last picture as a JPEG, or None if it isn't live any more."""
        if self.image is None or time.monotonic() - self.image[1] > OLD:
            return None
        return cv2.imencode('.jpg', self.bridge.imgmsg_to_cv2(self.image[0], 'bgr8'))[1].tobytes()

    def photos(self):
        """Return the names of the saved photos, the newest first."""
        if not os.path.isdir(self.folder):
            return []
        return sorted((name for name in os.listdir(self.folder)
                       if name.endswith('.jpg')), reverse=True)

    def status(self):
        """Return everything that the page shows."""
        now = time.monotonic()
        status = {name: value for name, (value, came) in list(self.data.items())
                  if now - came < OLD or name == 'photo'}
        track = self.track[:]
        status['track'] = track[::len(track) // MAX_TRACK + 1]
        status['photos'] = self.photos()[:6]
        status['events'] = self.events
        status['ended'] = self.ended
        return status

    def ask(self, word):
        """Pass a command on to the node's own thread."""
        self.asked.put(word)
        self.wake.trigger()

    def do_commands(self):
        """Send the commands that came from the page."""
        while True:
            try:
                word = self.asked.get_nowait()
            except Empty:
                return
            self.get_logger().info('button: ' + word)
            if word in self.triggers:
                self.triggers[word].call_async(Trigger.Request())
            else:
                self.command.publish(String(data=word))


def main():
    """Run the node until Ctrl+C."""
    run(WebPage)


if __name__ == '__main__':
    main()
