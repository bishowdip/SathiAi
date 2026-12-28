"""
The Delivery agent, with the Order and Box agents: what to do now.

WAITING > LOADING > DRIVING > ARRIVED > OPEN > RETURNING > WAITING
While it drives it can also be HOLDING (a person, the crossing), NEEDS_HELP or EMERGENCY_STOP.

The web page sends its wishes on /delivery/ask, and gets an answer on /delivery/answer.
"""
from collections import deque
import hashlib
import hmac
import json
import math

from delivery_robot.common import KEEP, REAL, run, STREET
from delivery_robot.route import Streets
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

BLOCKED_TIME = 10.0     # seconds without getting ahead before it looks for another way
HOLD_TIME = 40.0        # seconds of waiting for a person or the crossing before it asks for help
LID_NOTE = 'The lid is open. Close it, then press Go on.'
CLOSE_AFTER = 60.0      # seconds: then the box locks as soon as the lid is closed
BLOCK_LASTS = 300.0     # seconds until it tries a blocked path again
MOVING = ('DRIVING', 'RETURNING')


def fingerprint(token):
    """Return what the robot keeps of the customer's secret link: not the secret itself."""
    return hashlib.sha256(token.encode()).hexdigest()


def may_unlock(state, order, token):
    """Return (yes or no, reason). The Box agent's rule."""
    if order is None or not isinstance(token, str) or \
            not hmac.compare_digest(order['secret'], fingerprint(token)):
        return False, 'This is not the order that is in the box.'
    if state != 'ARRIVED':
        return False, 'The robot is not at your door yet.' if state != 'OPEN' else 'The box is already open.'
    return True, 'The box is opening.'


class DeliveryNode(Node):
    def __init__(self):
        super().__init__('delivery_node')
        self.wait_time = self.declare_parameter('wait_minutes', 5.0).value * 60
        self.streets = Streets(STREET)
        self.queue, self.order, self.done, self.number = deque(), None, [], 0
        self.state, self.before, self.since = 'WAITING', None, 0.0
        self.note, self.goal, self.names = '', 'home', ['home']
        self.route_number, self.blocked = 0, {}
        self.place, self.sure, self.drive = None, True, {}
        self.stopped, self.safety, self.board = False, '', ''
        self.unlocked, self.want_open, self.asked = None, False, 0.0      # None: the board said nothing yet
        self.hold_since = None

        self.route = self.create_publisher(Path, '/route', KEEP)
        self.unlock = self.create_publisher(Bool, '/box/unlock', 10)
        self.out = self.create_publisher(String, '/delivery/state', KEEP)
        self.answer = self.create_publisher(String, '/delivery/answer', 10)
        self.do = self.create_publisher(String, '/drive/do', 10)
        self.create_subscription(String, '/delivery/ask', self.on_ask, 10)
        self.create_subscription(PoseStamped, '/place/pose', self.on_place, 10)
        self.create_subscription(Bool, '/place/sure', lambda m: setattr(self, 'sure', m.data), 10)
        self.create_subscription(String, '/drive/status', lambda m: setattr(self, 'drive', json.loads(m.data)), 10)
        self.create_subscription(Bool, '/safety/stopped', lambda m: setattr(self, 'stopped', m.data), 10)
        self.create_subscription(String, '/safety/status', lambda m: setattr(self, 'safety', m.data), 10)
        self.create_subscription(String, '/board/status', lambda m: setattr(self, 'board', m.data), 10)
        self.create_subscription(Bool, '/box/unlocked', lambda m: setattr(self, 'unlocked', m.data), 10)
        self.stop_service = self.create_client(Trigger, '/stop')
        self.reset_service = self.create_client(Trigger, '/reset_stop')
        self.create_timer(0.2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def go_to_state(self, state, note=''):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state} {note}')
            self.state, self.since = state, self.now()
        self.note = note

    def on_place(self, msg):
        self.place = (msg.pose.position.x, msg.pose.position.y)

    # ---- wishes from the page ----

    def on_ask(self, msg):
        ask = json.loads(msg.data)
        try:
            ok, text = self.decide(ask)
        except (KeyError, TypeError) as error:
            ok, text = False, f'Strange message: {error}'
        self.answer.publish(String(data=json.dumps({'id': ask.get('id'), 'ok': ok, 'text': text})))
        self.tell()

    def decide(self, ask):
        """Return (yes or no, text) for one wish."""
        do = ask['do']
        if do == 'order':
            if ask['door'] not in STREET['doors']:
                return False, 'There is no such door.'
            if len(self.queue) >= 10:
                return False, 'Too many orders are waiting. Please try later.'
            self.number += 1
            self.queue.append({'number': self.number, 'door': ask['door'], 'name': str(ask['name'])[:40],
                               'secret': ask['secret'], 'result': 'waiting'})
            return True, str(self.number)
        if do == 'go':
            if self.state != 'LOADING':
                return False, 'There is nothing to load now.'
            self.want_open = False
            self.note = 'Close the lid. Then the lock shuts and the robot drives.'
            return True, self.note
        if do == 'unlock':
            ok, text = may_unlock(self.state, self.order, ask.get('token'))
            if ok:
                self.want_open = True
                self.note = 'The box is opening.'
            return ok, text
        if do == 'close':
            if self.state != 'OPEN' or not may_unlock('ARRIVED', self.order, ask.get('token'))[0]:
                return False, 'The box is not open.'
            self.want_open = False
            self.note = 'Thank you! Please close the lid.'
            return True, self.note
        if do == 'stop':
            self.stop_service.call_async(Trigger.Request())
            return True, 'Stopped.'
        if do == 'continue':
            self.blocked.clear()
            self.reset_service.call_async(Trigger.Request())
            if self.state in ('NEEDS_HELP', 'EMERGENCY_STOP'):
                if self.unlocked and not self.want_open:
                    self.unlock.publish(Bool(data=False))
                self.go_to_state('RESUMING', 'Checking that all is well.')
            return True, 'The robot tries to go on.'
        if do == 'back':
            if REAL:
                return False, 'The real robot can not drive backwards. Push it by hand.'
            if self.state != 'NEEDS_HELP' and self.state != 'EMERGENCY_STOP':
                return False, 'Press Stop first.'
            self.do.publish(String(data='back'))
            return True, 'It backs up 20 cm, if the way behind is free.'
        if do == 'home':
            if self.state in ('DRIVING', 'NEEDS_HELP', 'ARRIVED') and not self.want_open and not self.stopped:
                self.finish('brought back')
                self.drive_to('home', 'RETURNING')
                return True, 'It drives home.'
            return False, 'It can not do that now.'
        return False, 'Unknown wish.'

    # ---- driving ----

    def drive_to(self, goal, state):
        """Ask the Route agent for a way, and send it to the Driving agent."""
        self.goal = goal
        now = self.now()
        self.blocked = {key: t for key, t in self.blocked.items() if now - t < BLOCK_LASTS}
        points, names = self.streets.find(self.place, goal, self.blocked)
        if points is None:
            self.send_route([])
            self.before = state
            self.go_to_state('NEEDS_HELP', 'Every way is blocked.')
            return
        self.names = names
        self.send_route(points, 0.0 if goal == 'home' else None)
        self.hold_since = None
        self.go_to_state(state)

    def send_route(self, points, yaw=None):
        self.route_number += 1
        path = Path()
        path.header.frame_id = f'map#{self.route_number}'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 0.0
            if yaw is not None:
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(pose)
        self.route.publish(path)

    def finish(self, result):
        """The order is over. Its link can't open the box any more."""
        if self.order:
            self.order['result'] = result
            self.done.append(self.order)
            self.order = None

    def tick(self):
        now = self.now()
        if self.place is None:
            self.note = 'Starting: finding its place on the map.'
            return self.tell()
        if self.stopped and self.state not in ('EMERGENCY_STOP', 'RESUMING'):
            self.send_route([])
            if self.state != 'NEEDS_HELP':
                self.before = self.state
            self.go_to_state('EMERGENCY_STOP')
        if self.unlocked and self.state in MOVING:      # the board has cut the motors
            self.send_route([])
            self.before = self.state
            self.go_to_state('NEEDS_HELP', LID_NOTE)
        getattr(self, 'do_' + self.state.lower())(now)
        # The box: ask again until the board has done it
        # A lid that opened although it was locked needs a person: then it does not ask by itself
        asks = self.want_open or self.state in ('LOADING', 'OPEN')
        if asks and self.unlocked != self.want_open and now - self.asked > 2.0:
            self.asked = now
            self.unlock.publish(Bool(data=self.want_open))
        elif self.unlocked == self.want_open:
            self.asked = 0.0
        self.tell()

    def do_waiting(self, now):
        if self.unlocked is None:
            self.note = 'Waiting for the ESP32 to say that the box is locked.'
            return
        self.note = ''
        if self.queue:
            self.order = self.queue.popleft()
            self.want_open = True
            self.go_to_state('LOADING', 'Put the parcel in, then press Go.')

    def do_loading(self, now):
        if not self.want_open and not self.unlocked:
            self.drive_to(self.order['door'], 'DRIVING')

    def do_driving(self, now):
        state = self.drive.get('state')
        if self.drive.get('route') != str(self.route_number):
            return      # still the news about the old route
        if not self.sure:
            self.send_route([])
            self.before = self.state
            self.go_to_state('NEEDS_HELP', 'It is not sure where it is.')
        elif state == 'arrived' or (state == 'idle' and self.drive.get('left') == 0):
            if self.goal == 'home':
                self.go_to_state('WAITING')
            else:
                self.go_to_state('ARRIVED', 'Waiting for the customer.')
        elif state == 'blocked' and self.drive.get('stuck', 0) > BLOCKED_TIME:
            edge_end = self.streets.way_ahead(self.place, self.names)
            self.blocked[edge_end] = now
            self.get_logger().info(f'blocked on {sorted(edge_end[0])}, looking for another way')
            self.drive_to(self.goal, self.state)
            if self.state != 'NEEDS_HELP':
                self.note = 'The way was blocked. Taking another one.'
        elif state and state.startswith('waiting'):
            self.hold_since = self.hold_since or now
            if now - self.hold_since > HOLD_TIME:
                self.send_route([])
                self.before = self.state
                self.go_to_state('NEEDS_HELP', 'Something is in the way for a long time.')
        else:
            self.hold_since = None

    do_returning = do_driving

    def do_arrived(self, now):
        if self.unlocked and self.want_open:
            self.go_to_state('OPEN', 'Take the parcel out, then close the box.')
        elif not self.want_open and now - self.since > self.wait_time:
            self.finish('nobody came')
            self.drive_to('home', 'RETURNING')

    def do_open(self, now):
        if self.want_open and now - self.since > CLOSE_AFTER:
            self.want_open = False
            self.note = 'Please close the lid.'
        if not self.want_open and not self.unlocked:
            self.finish('delivered')
            self.drive_to('home', 'RETURNING')

    def do_needs_help(self, now):
        pass

    def do_emergency_stop(self, now):
        self.note = self.safety

    def do_resuming(self, now):
        """After the operator pressed Go on."""
        if now - self.since < 1.5:      # the lock needs a moment too
            return
        if self.stopped:
            self.go_to_state('EMERGENCY_STOP', self.safety)
        elif self.unlocked and self.before in MOVING:
            self.go_to_state('NEEDS_HELP', LID_NOTE)
        elif not self.sure:
            self.go_to_state('NEEDS_HELP', 'It is not sure where it is.')
        elif self.before in MOVING:
            self.drive_to(self.goal, self.before)
        else:
            self.go_to_state(self.before or 'WAITING')

    def tell(self):
        shown = self.state
        if shown in MOVING and self.drive.get('state', '').startswith('waiting'):
            shown = 'HOLDING'
        clean = [{k: v for k, v in o.items() if k != 'secret'}
                 for o in [*self.done[-20:], *([self.order] if self.order else []), *self.queue]]
        self.out.publish(String(data=json.dumps({
            'state': shown, 'going': self.goal, 'back': self.state == 'RETURNING', 'note': self.note,
            'order': self.order['number'] if self.order else None, 'orders': clean,
            'drive': self.drive.get('state', ''), 'left': self.drive.get('left', 0), 'unlocked': bool(self.unlocked),
            'closing': bool(self.unlocked) and not self.want_open,
            'safety': self.safety, 'board': self.board, 'sure': self.sure})))


def main():
    run(DeliveryNode)
