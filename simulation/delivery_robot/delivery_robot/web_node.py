"""
The order page, the shop page and the page that shows it all.

http://localhost:6081        everything on one screen
http://localhost:6081/order  the customer's phone
http://localhost:6081/shop   the shop: load, send, watch, stop, help

Each order gets a long secret link. Only the phone with this link can open the box.

On the real robot every phone in the Wi-Fi can reach these pages. So the shop's page needs a key
there: SATHI_SHOP_KEY. Open it once as /shop?key=..., then the browser remembers it.
"""
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import secrets
import threading
from urllib.parse import quote

import cv2
from delivery_robot.common import (
    FRONT_X, HALF_WIDTH, KEEP, REAL, REAR_X, run, scan_points, SHARE, STREET, to_floor)
from delivery_robot.delivery_node import fingerprint
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

PORT = 6081
SHOP_KEY = os.environ.get('SATHI_SHOP_KEY', '')
PAGES = {'/': 'index.html', '/order': 'order.html', '/shop': 'shop.html'}
if REAL:        # no Gazebo there
    PAGES['/'] = 'order.html'
SHOP_WISHES = ('go', 'stop', 'continue', 'back', 'home')
STREET_WISHES = ('barrier_on', 'barrier_off', 'person')


class WebNode(Node):
    def __init__(self):
        super().__init__('web_node')
        self.state, self.map_png, self.map_info = {}, b'', {}
        self.place, self.scan, self.people, self.route, self.fit = None, [], [], [], 0.0
        self.waiting, self.answers = {}, {}
        self.tokens = {}            # secret link -> order number
        self.ask_topic = self.create_publisher(String, '/delivery/ask', 10)
        self.street = self.create_publisher(String, '/sim/do', 10)
        self.create_subscription(String, '/delivery/state', lambda m: setattr(self, 'state', json.loads(m.data)), KEEP)
        self.create_subscription(String, '/delivery/answer', self.on_answer, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, KEEP)
        self.create_subscription(PoseStamped, '/place/pose', self.on_place, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseArray, '/people', self.on_people, 10)
        self.create_subscription(Float32, '/place/fit', lambda m: setattr(self, 'fit', m.data), 10)
        self.create_subscription(Path, '/route', self.on_route, KEEP)
        server = ThreadingHTTPServer(('0.0.0.0', PORT), type('Handler', (Handler,), {'node': self}))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f'pages: http://localhost:{PORT}')

    def on_map(self, msg):
        cells = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        picture = np.full((*cells.shape, 4), 0, np.uint8)
        picture[cells == 0] = (252, 250, 248, 255)
        picture[cells > 50] = (70, 60, 50, 255)
        self.map_png = cv2.imencode('.png', picture[::-1])[1].tobytes()
        self.map_info = {'x': msg.info.origin.position.x, 'y': msg.info.origin.position.y,
                         'w': msg.info.width * msg.info.resolution, 'h': msg.info.height * msg.info.resolution}

    def on_place(self, msg):
        p = msg.pose
        self.place = (p.position.x, p.position.y, 2 * float(np.arctan2(p.orientation.z, p.orientation.w)))

    def on_scan(self, msg):
        if self.place:
            self.scan = np.round(to_floor(self.place, scan_points(msg)[::3]), 2).tolist()

    def on_people(self, msg):
        if self.place:
            seen = [[p.position.x, p.position.y] for p in msg.poses]
            self.people = np.round(to_floor(self.place, seen), 2).tolist() if seen else []

    def on_route(self, msg):
        self.route = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]

    def on_answer(self, msg):
        answer = json.loads(msg.data)
        event = self.waiting.get(answer['id'])
        if event:
            self.answers[answer['id']] = answer
            event.set()

    def ask(self, **wish):
        """Ask the Delivery agent and wait for its answer."""
        number = secrets.token_hex(6)
        self.waiting[number] = event = threading.Event()
        self.ask_topic.publish(String(data=json.dumps({'id': number, **wish})))
        event.wait(3.0)
        del self.waiting[number]
        answer = self.answers.pop(number, None) or {'ok': False, 'text': 'The robot does not answer.'}
        return {'ok': answer['ok'], 'text': answer['text']}

    def post(self, path, body):
        """Return the answer to one button."""
        if path == '/api/order':
            token = secrets.token_urlsafe(18)
            answer = self.ask(do='order', door=str(body.get('door')), name=body.get('name') or 'Customer',
                              secret=fingerprint(token))
            if answer['ok']:
                self.tokens[token] = int(answer['text'])
                answer['token'] = token
            return answer
        if path in ('/api/unlock', '/api/close'):
            return self.ask(do=path[5:], token=body.get('token'))
        if path == '/api/shop' and body.get('do') in SHOP_WISHES:
            return self.ask(do=body['do'])
        if path == '/api/street' and not REAL and body.get('do') in STREET_WISHES:
            self.street.publish(String(data=body['do']))
            return {'ok': True, 'text': 'Done.'}
        return None

    def customer_view(self, token):
        """Return what one customer may see: only their own order."""
        number = self.tokens.get(token)
        order = next((o for o in self.state.get('orders', []) if o['number'] == number), None)
        if order is None:
            return None
        mine = self.state.get('order') == number
        ahead = sum(o['result'] == 'waiting' and o['number'] < number for o in self.state['orders'])
        return {'number': number, 'door': order['door'], 'name': order['name'], 'result': order['result'],
                'state': self.state['state'] if mine else 'QUEUE', 'ahead': ahead,
                'left': self.state['left'] if mine else 0, 'unlocked': mine and self.state['unlocked'],
                'closing': mine and self.state['closing'], 'drive': self.state['drive'] if mine else ''}


class Handler(BaseHTTPRequestHandler):
    node = None

    def reply(self, code, kind, body):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Referrer-Policy', 'no-referrer')      # the order link is secret
        self.end_headers()
        self.wfile.write(body)

    def json(self, data, code=200):
        self.reply(code, 'application/json', json.dumps(data).encode())

    def is_shop(self):
        """Return True if this browser has shown the shop's key. The simulation needs none."""
        if not REAL:
            return True
        cookies = dict(c.strip().partition('=')[::2] for c in self.headers.get('Cookie', '').split(';'))
        return bool(SHOP_KEY) and hmac.compare_digest(cookies.get('shop', '').encode(), SHOP_KEY.encode())

    def do_GET(self):
        node, (path, _, query) = self.node, self.path.partition('?')
        if REAL and path == '/shop' and query.startswith('key='):
            self.send_response(303)
            self.send_header('Set-Cookie', f'shop={quote(query[4:])}; Path=/; HttpOnly; SameSite=Strict')
            self.send_header('Location', '/shop')
            self.send_header('Content-Length', '0')
            return self.end_headers()
        if path in ('/shop', '/api/state') and not self.is_shop():
            return self.reply(403, 'text/plain; charset=utf-8', b'Only for the shop. Open the link with the key.')
        if path in PAGES or path.startswith('/o/'):
            page = PAGES.get(path, 'order.html')
            return self.reply(200, 'text/html; charset=utf-8', (SHARE / 'web' / page).read_bytes())
        if path == '/style.css':
            return self.reply(200, 'text/css', (SHARE / 'web/style.css').read_bytes())
        if path == '/map.png':
            return self.reply(200, 'image/png', node.map_png)
        if path == '/api/doors':
            return self.json({k: {'name': d['name'], 'mark': d['mark'], 'colour': [
                round(255 * float(c)) for c in d['colour'].split()]} for k, d in STREET['doors'].items()})
        if path == '/api/state':
            return self.json({**node.state, 'map': node.map_info, 'place': node.place, 'scan': node.scan,
                              'people': node.people, 'route': node.route, 'fit': round(node.fit, 2),
                              'real': REAL, 'body': [REAR_X, FRONT_X, HALF_WIDTH]})
        if path.startswith('/api/order/'):
            view = node.customer_view(path[11:])
            return self.json(view or {}, 200 if view else 404)
        self.json({}, 404)

    def do_POST(self):
        # Only our own pages may press the buttons: other sites can't send this type without asking first
        if self.headers.get('Content-Type') != 'application/json':
            return self.json({'ok': False, 'text': 'Send JSON.'}, 415)
        if self.path in ('/api/shop', '/api/street') and not self.is_shop():
            return self.json({'ok': False, 'text': 'Only for the shop.'}, 403)
        try:
            body = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 5000)))
            answer = self.node.post(self.path, body)
        except (ValueError, AttributeError):
            return self.json({'ok': False, 'text': 'Strange message.'}, 400)
        self.json(answer or {'ok': False, 'text': 'Not found.'}, 200 if answer else 404)

    def log_message(self, *_):
        pass


def main():
    run(WebNode)
