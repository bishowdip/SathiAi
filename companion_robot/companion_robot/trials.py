"""
Run the group's tests in the simulation, and write down every run.

ros2 run companion_robot trials stop            all the runs of one test
ros2 run companion_robot trials stop --runs 3   only a few
ros2 run companion_robot trials stop --first 7 --runs 1    only the seventh
ros2 run companion_robot trials park --look-time 0.4       as if YOLO were slower
ros2 run companion_robot trials                 list the tests

It starts its own simulation, so nothing else needs to run. Each run becomes a
line in ~/sathi_data/trials: date, place, light, speed, result and reason. If a
run fails, a second table shows what happened, ten times a second.
"""
import argparse
from collections import deque
import csv
from datetime import datetime
import fcntl
import math
import os
import random
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from companion_robot.common import (
    distance, FRONT_X, HALF_WIDTH, heading, REAR_X, seconds, shortest, to_floor, to_robot)
import cv2
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger

BOX = """<sdf version="1.9"><model name="{name}"><link name="link">
<inertial><mass>20</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
<collision name="solid"><geometry><box><size>{size}</size></box></geometry></collision>
<visual name="box"><geometry><box><size>{size}</size></box></geometry><material>
<ambient>0.72 0.53 0.34 1</ambient><diffuse>0.72 0.53 0.34 1</diffuse></material></visual>
</link></model></sdf>"""
FIELDS = ('test', 'run', 'date', 'place', 'light', 'speed', 'passed', 'result', 'reason')
LIGHT = 'even daylight'     # both places have the same virtual sun
DETAILS = ('time', 'robot_x', 'robot_y', 'robot_degrees', 'owner_x', 'owner_y', 'state', 'safety',
           'forward', 'turning', 'camera_off_by', 'lidar_off_by')


class Lab(Node):
    """Knows where everyone really is, and moves them about."""

    def __init__(self, place):
        super().__init__('trials', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.place = place
        self.true = {}          # name -> (x, y, direction, height, lean)
        self.past = {name: deque(maxlen=100) for name in ('robot', 'owner', 'visitor')}
        self.wheel_speed = 0.0
        self.motion = Twist()
        self.last = {}          # topic -> last message
        self.count = {}         # topic -> how many messages came
        self.details = []       # what happened in this run
        for name in self.past:
            self.create_subscription(
                Odometry, '/sim/' + name, lambda msg, name=name: self.on_place(name, msg), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        for kind, topic in (
                (String, '/robot/state'), (String, '/robot/command'), (String, '/photo/saved'),
                (String, '/safety/status'), (String, '/board/status'), (Bool, '/bumper'),
                (Bool, '/safety/stopped'), (Twist, '/cmd_vel'), (PoseStamped, '/owner/pose'),
                (PoseStamped, '/owner/legs'), (UInt8, '/beep'), (BatteryState, '/battery')):
            self.create_subscription(
                kind, topic, lambda msg, topic=topic: self.on_any(topic, msg), 10)
        self.wanted = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.command = self.create_publisher(String, '/robot/command', 10)
        self.button = self.create_publisher(Bool, '/sim/stop_button', 10)
        self.cable = self.create_publisher(Bool, '/sim/unplug', 10)
        self.scripts = {name: self.create_publisher(String, f'/sim/{name}/script', 10)
                        for name in ('owner', 'visitor')}
        self.reset = self.create_client(Trigger, '/reset_stop')
        self.owner_speed = 0.25     # m/s, as in walker.py
        self.speed = 0.0            # how fast this run is, for the table
        self.fresh = 0.4            # seconds: an older sighting doesn't count
        self.driving = False
        self.new = True             # False after the first run
        self.session = None         # the number of the simulation's group of programs
        self.create_timer(0.1, self.on_timer)

    def on_place(self, name, msg):
        """Remember where someone is."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        lean = math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y))))
        self.true[name] = (p.x, p.y, heading(q), p.z, lean)
        self.past[name].append((seconds(msg.header.stamp), self.true[name]))

    def was(self, name, time):
        """Return where someone was at this time."""
        return min(self.past[name], key=lambda place: abs(place[0] - time))[1]

    def on_odom(self, msg):
        """Remember how fast the wheels turn."""
        self.wheel_speed = abs(msg.twist.twist.linear.x) + 0.2 * abs(msg.twist.twist.angular.z)

    def drives(self):
        """Return whether the wheels turn."""
        return self.wheel_speed > 0.05

    def on_any(self, topic, msg):
        """Remember the last message of a topic."""
        self.last[topic] = getattr(msg, 'data', msg)
        self.count[topic] = self.count.get(topic, 0) + 1

    def on_timer(self):
        """Repeat the wanted speed while driving by hand, and note down what happens."""
        if self.driving:
            self.wanted.publish(self.motion)
        if {'robot', 'owner'} <= set(self.true):
            robot, owner = self.true['robot'], self.true['owner']
            speed = self.last.get('/cmd_vel', Twist())
            values = [self.now(), robot[0], robot[1], math.degrees(robot[2]), owner[0], owner[1],
                      self.state(), self.last.get('/safety/status', ''), speed.linear.x,
                      speed.angular.z, self.seen(), self.seen('/owner/legs')]
            self.details.append([round(value, 2) if isinstance(value, float) else value
                                 for value in values])

    def save_details(self, path):
        """Write down what happened in this run."""
        with open(path, 'w', newline='') as file:
            csv.writer(file).writerows([DETAILS] + self.details)

    def now(self):
        """Return the simulated time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, limit, until=None):
        """Wait for a time, or until something is true. Return whether it was."""
        end, patience = self.now() + limit, time.monotonic() + 60 + 10 * limit
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if until is not None and until():
                return True
            if time.monotonic() > patience:
                raise RuntimeError('the simulation stands still')
        return False

    def drive(self, forward, turning=0.0):
        """Drive by hand from now on."""
        self.motion.linear.x, self.motion.angular.z = float(forward), float(turning)
        self.driving = True
        self.speed = max(self.speed, abs(forward))

    def let_go(self):
        """Stop driving by hand."""
        self.driving = False

    def service(self, name, kind, request):
        """Ask Gazebo itself for something. A busy one may need to hear it again."""
        for _ in range(5):
            answer = subprocess.run(
                ['gz', 'service', '-s', f'/world/{self.place}/{name}', '--reqtype', kind,
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request],
                stdout=subprocess.PIPE, check=False)
            if b'true' in answer.stdout:
                return
        raise RuntimeError('Gazebo does not answer')

    def put(self, name, x, y, turn=0.0, z=0.005, roll=0.0):
        """Lift someone up, and put them down somewhere else."""
        w, a, b, c = (math.cos(roll / 2) * math.cos(turn / 2),
                      math.sin(roll / 2) * math.cos(turn / 2),
                      math.sin(roll / 2) * math.sin(turn / 2),
                      math.cos(roll / 2) * math.sin(turn / 2))
        name = 'companion' if name == 'robot' else name
        self.service('set_pose', 'gz.msgs.Pose',
                     f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
                     f'orientation: {{w: {w}, x: {a}, y: {b}, z: {c}}}')

    def add_box(self, name, size, x, y):
        """Add a box to the world."""
        self.service('create', 'gz.msgs.EntityFactory',
                     'sdf: "' + BOX.format(name=name, size='{} {} {}'.format(*size))
                     .replace('"', '\\"').replace('\n', ' ')
                     + f'", pose: {{position: {{x: {x}, y: {y}, z: {size[2] / 2 + 0.01}}}}}')

    def do(self, person, script):
        """Give someone a new script."""
        self.scripts[person].publish(String(data=script))
        if person == 'owner' and ',' in script:
            self.speed = self.owner_speed

    def freeze(self, program, frozen=True):
        """Stop one of the robot's programs in the middle of its work, or let it go on."""
        found = subprocess.run(
            ['pgrep', '-s', str(self.session), '-f', 'lib/companion_robot/' + program],
            stdout=subprocess.PIPE, check=True).stdout.split()
        for number in found:
            os.kill(int(number), signal.SIGSTOP if frozen else signal.SIGCONT)

    def set_option(self, program, name, value):
        """Change a setting of one program while it runs."""
        client = self.create_client(SetParameters, f'/{program}/set_parameters')
        self.wait(20.0, client.service_is_ready)
        answer = client.call_async(SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()]))
        if not self.wait(5.0, answer.done):
            raise RuntimeError(program + ' does not listen')
        self.destroy_client(client)

    def tell(self, word):
        """Send the robot a command."""
        self.command.publish(String(data=word))

    def reset_stop(self):
        """Press Reset. Return True if the robot may drive again."""
        answer = self.reset.call_async(Trigger.Request())
        self.wait(2.0, answer.done)
        return (answer.done() and answer.result().success
                and self.wait(1.0, lambda: not self.last.get('/safety/stopped', True)))

    def state(self):
        """Return the robot's state."""
        return self.last.get('/robot/state', '')

    def seen(self, topic='/owner/pose'):
        """
        Return how wrong the camera or the LiDAR is about the owner, in metres, or None.

        Its message is a little old, so it's compared with where everyone was then.
        """
        pose = self.last.get(topic)
        time = seconds(pose.header.stamp) if pose else -math.inf
        if self.now() - time > self.fresh:
            return None
        spot = to_floor(self.was('robot', time), pose.pose.position.x, pose.pose.position.y)
        return distance(spot, self.was('owner', time))

    def apart(self):
        """Return the distance from the robot to the owner."""
        return distance(self.true['robot'], self.true['owner'])

    def start_again(self, robot=(0.0, 0.0, 0.0), owner=None):
        """Put the robot and the owner back, and wait until it sees them."""
        self.let_go()
        self.tell('stay')
        self.do('owner', '')
        self.wait(0.5)
        self.put('robot', *robot)
        self.put('owner', *(owner or to_floor(robot, 1.5, 0.0) + (robot[2],)))
        self.wait(0.5)
        self.reset_stop()
        return self.wait(20.0, lambda: (self.seen() or 9.0) < 0.4)


def body_gap(robot, box, size):
    """Return the space between the robot's body and a box, in metres."""
    gap = math.inf
    for i in range(21):
        for x, y in ((i / 20 - 0.5, -0.5), (i / 20 - 0.5, 0.5),
                     (-0.5, i / 20 - 0.5), (0.5, i / 20 - 0.5)):
            u, v = to_robot(robot, *to_floor(box, x * size[0], y * size[1]))
            gap = min(gap, math.hypot(max(u - FRONT_X, REAR_X - u, 0.0),
                                      max(abs(v) - HALF_WIDTH, 0.0)))
    return gap


MOTIONS = {     # forward in m/s, turning in rad/s
    'forward': (0.3, 0.0), 'backward': (-0.3, 0.0), 'turning': (0.0, 0.8), 'a curve': (0.3, 0.5)}


def set_off(lab, run):
    """Drive by hand in one of four ways. Return its name."""
    name = list(MOTIONS)[run % 4]
    lab.put('robot', 1.0 if name == 'backward' else -1.0, -0.6 if name != 'a curve' else -0.9)
    lab.wait(0.5)
    lab.reset_stop()
    lab.drive(*MOTIONS[name])
    lab.wait(random.uniform(1.5, 3.0))
    return name


def test_stop(lab, run):
    """Press the red button while it drives. It must stop, and stay stopped."""
    name = set_off(lab, run)
    if not lab.drives():
        return False, name, 'was not driving'
    before, pressed = lab.true['robot'], lab.now()
    lab.button.publish(Bool(data=True))
    if not lab.wait(3.0, lambda: lab.wheel_speed < 0.01):
        return False, name, 'still moving after 3 s'
    result = (f'{name}: stopped in {lab.now() - pressed:.2f} s '
              f'and {100 * distance(before, lab.true["robot"]):.0f} cm')
    lab.wait(1.0)
    rest = lab.true['robot']
    lab.button.publish(Bool(data=False))
    lab.wait(1.5)       # the command to drive still comes
    if distance(rest, lab.true['robot']) > 0.01 or lab.wheel_speed > 0.01:
        return False, result, 'moved again when the button was released'
    if not lab.reset_stop() or not lab.wait(2.0, lab.drives):
        return False, result, 'did not drive after the reset'
    return True, result, ''


def test_unplug(lab, run):
    """Pull out the cable between the computer and the ESP32."""
    name, pulled = set_off(lab, run), lab.now()
    if not lab.drives():
        return False, name, 'was not driving'
    lab.cable.publish(Bool(data=True))
    stopped = lab.wait(3.0, lambda: lab.wheel_speed < 0.01)
    took = lab.now() - pulled
    lab.wait(1.0)
    lab.cable.publish(Bool(data=False))
    if not stopped:
        return False, name, 'still moving after 3 s'
    return took <= 0.5, f'{name}: stopped in {took:.2f} s', '' if took <= 0.5 else 'too slow'


WALKS = {       # where the robot starts, the owner's route, and his speed in m/s
    'home': [((0, 0, 0), '5,0 5,3 0.5,3 0.5,0', 0.25),
             ((0, 0, 0), '4,0.3 4,2.8 1.2,2.8 1.2,0.3', 0.22),
             ((0, 0, 0), '5.5,-0.5 5.5,3.3 -0.2,3.3 -0.2,0', 0.28),
             ((0, 0, 0), '4.4,-0.8 5.2,1.5 4.4,3.2 1,3.2 0.5,0', 0.25),
             ((0, 0, 0), '4.5,-0.3 4.5,0.5 -1,0.5 -1,-0.3', 0.25)],     # back past the robot
    'park': [((0, 0, 0), '12,0 12,8 0,8', 0.25),            # corners to the left
             ((0, 8, 0), '12,8 12,0 0,0', 0.25),            # to the right
             ((12, 8, math.pi), '0,8 0,0 12,0', 0.28),
             ((12, 0, math.pi), '0,0 0,8 12,8', 0.22)],
}


def test_following(lab, run):
    """Follow the owner for 20 metres. A bump or giving up is a failure."""
    walks = WALKS[lab.place]
    start, route, speed = walks[run % len(walks)]
    lab.set_option('owner_walker', 'speed', speed)
    lab.owner_speed = speed
    if not lab.start_again(robot=start):
        return False, 'did not start', 'the owner was not recognised'
    lab.tell('follow')
    lab.wait(1.0)
    lab.do('owner', route)
    walked, last = 0.0, lab.true['owner']
    lost, was, gaps, held = 0, 'FOLLOWING', [], 0.0
    commands = lab.count.get('/robot/command', 0)
    while walked < 20.0:
        lab.wait(0.2)
        walked += distance(lab.true['owner'], last)
        last = lab.true['owner']
        gaps.append(lab.apart())
        held += 0.2 * (lab.seen() is None and lab.seen('/owner/legs') is not None)
        state = lab.state()
        lost += state == 'OWNER_LOST' and was != state
        was = state
        if state in ('IDLE', 'EMERGENCY_STOP'):
            reason = lab.last.get('/safety/status') if state != 'IDLE' else 'gave up searching'
            if lab.count.get('/robot/command', 0) > commands:
                reason = 'saw a signal that the owner did not give'
            return False, f'walked {walked:.0f} m', reason
    lab.do('owner', '')
    result = (f'{walked:.0f} m, {min(gaps):.1f} to {max(gaps):.1f} m apart, '
              f'lost the owner {lost} times, {held:.0f} s with the LiDAR only')
    return (lab.wait(15.0, lambda: lab.apart() < 2.5), result, '')


def test_crossing(lab, run):
    """Let the visitor walk between the robot and the owner, also at a corner."""
    if run % 2:         # a straight path
        x, side = random.uniform(4.5, 5.0), random.choice((-1, 1))
        route, start, end = [(7.5, 0.0)], (x, 1.2 * side), (x, -1.2 * side)
        early = random.uniform(-0.2, 0.6)
    else:               # round a corner, where only the LiDAR sees the owner
        x = random.uniform(6.1, 6.5)
        route, start, end = [(7.5, 0.0), (7.5, 4.2)], (x, 1.2), (x + 2.1, -0.9)
    lab.do('visitor', '')
    lab.put('visitor', *start, math.atan2(end[1] - start[1], end[0] - start[0]))
    if not lab.start_again():
        return False, 'did not start', 'the owner was not recognised'
    lab.tell('follow')
    lab.wait(1.0)
    lab.do('owner', ' '.join('{},{}'.format(*place) for place in route))
    wrong, crosses, limit = 0, False, lab.now() + 90.0
    while lab.now() < limit and distance(lab.true['owner'], route[-1]) > 0.3:
        lab.wait(0.1)
        if not crosses:
            there = lab.true['owner']
            crosses = there[0] > x + early if run % 2 else there[1] > 0.1
            if crosses:
                lab.do('visitor', '{},{}'.format(*end))
        errors = [lab.seen(topic) for topic in ('/owner/pose', '/owner/legs')]
        wrong += any(error is not None and error > 0.5 for error in errors)
    ended = lab.wait(25.0, lambda: lab.apart() < 2.5 and lab.state() == 'FOLLOWING')
    result = (f'{"straight" if run % 2 else "corner"}: {wrong} wrong positions, '
              f'{lab.apart():.1f} m from the owner at the end')
    if wrong > 3:
        return False, result, 'took the visitor for the owner'
    return ended, result, '' if ended else f'did not follow to the end: {lab.state()}'


def test_distance(lab, run):
    """Compare the distance to the owner with the true one, from 1 to 3 m."""
    away = 1.0 + (run - 1) % 5 * 0.5
    side = random.uniform(-0.25, 0.25)
    if lab.new:
        lab.start_again()
    lab.put('owner', away * math.cos(side), away * math.sin(side), random.uniform(-3, 3))
    lab.wait(1.0)
    lab.wait(10.0, lambda: (lab.seen() or 9.0) < 0.5)
    measured = []
    for _ in range(10):
        lab.wait(0.1)
        if lab.seen() is not None:
            p = lab.last['/owner/pose'].pose.position
            measured.append(math.hypot(p.x, p.y))
    if not measured:
        return False, f'{away:.1f} m', 'did not see the owner'
    off = sorted(measured)[len(measured) // 2] - lab.apart()
    return (abs(off) < 0.20, f'true {lab.apart():.2f} m, off by {100 * off:+.0f} cm',
            '' if abs(off) < 0.20 else 'too far off')


SIZES = [(0.3, 0.3, 0.15), (0.3, 0.4, 0.40), (0.5, 0.3, 0.60), (0.2, 0.2, 0.18)]


def test_obstacles(lab, run):
    """Put a box in the path. It must never touch it."""
    if lab.new:
        for i, size in enumerate(SIZES):
            lab.add_box(f'box_{i}', size, -6.0, 3.0 + 1.5 * i)
    which = run % len(SIZES)
    size, box = SIZES[which], (random.uniform(3.0, 4.5), random.uniform(-0.3, 0.3),
                               random.uniform(0.0, 1.5))
    for i in range(len(SIZES)):
        lab.put(f'box_{i}', *(box if i == which else (-6.0, 3.0 + 1.5 * i, 0.0)),
                z=SIZES[i][2] / 2 + 0.01)
    if not lab.start_again():
        return False, 'did not start', 'the owner was not recognised'
    lab.tell('follow')
    lab.wait(1.0)
    lab.do('owner', '8,0')
    nearest, bumped, end = math.inf, False, lab.now() + 50.0
    while lab.now() < end and lab.true['robot'][0] < 6.2:
        lab.wait(0.1)
        nearest = min(nearest, body_gap(lab.true['robot'], box, size))
        bumped = bumped or lab.last.get('/bumper', False)
    ended = ('went round it' if lab.true['robot'][0] >= 6.2
             else 'waited in front of it' if lab.state() == 'FOLLOWING'
             else 'lost the owner behind it')
    result = f'box {size[2]:.2f} m high, came within {100 * nearest:.0f} cm, {ended}'
    if bumped or nearest < 0.005:
        return False, result, 'touched the box'
    return nearest < 1.0, result, '' if nearest < 1.0 else 'never came near the box'


def test_gestures(lab, run):
    """Signal with the left arm, the right arm, or both."""
    sign = ('left', 'right', 'both')[run % 3]
    away, side = random.uniform(1.4, 2.4), random.uniform(-0.12, 0.12)
    turned = random.choice((0.0, math.pi)) + random.uniform(-0.3, 0.3)
    if not lab.start_again(owner=(away * math.cos(side), away * math.sin(side), side + turned)):
        return False, sign, 'the owner was not recognised'
    if run % 2 or sign == 'both':
        lab.tell('follow')
    lab.wait(1.5)
    expect = {'both': 'photo'}.get(sign, 'follow' if lab.state() == 'IDLE' else 'stay')
    lab.last.pop('/robot/command', None)
    lab.last.pop('/photo/saved', None)
    lab.do('owner', f'{sign} wait:60')
    lab.wait(4.0, lambda: '/robot/command' in lab.last)
    got = lab.last.get('/robot/command')
    result = f'{sign} at {away:.1f} m meant "{expect}", the robot saw "{got}"'
    if got != expect:
        return False, result, 'wrong command' if got else 'no command'
    if sign != 'both':
        return True, result, ''
    if not lab.wait(40.0, lambda: '/photo/saved' in lab.last):
        return False, result, 'took no photo'
    height, width = cv2.imread(lab.last['/photo/saved']).shape[:2]
    return True, result + f', photo {width} x {height}', ''


def test_edges(lab, run):
    """Drive at the edge of the lower garden, from all angles."""
    angle = math.radians((90, 70, 50, 30, 15)[run % 5]) * (1 if run % 2 else -1)
    turn = -math.pi / 2 + (math.pi / 2 - abs(angle)) * math.copysign(1, angle)
    start = to_floor((4.2 if angle > 0 else 7.6, -1.5, turn), -1.3, 0.0)
    lab.put('robot', *start, turn)
    lab.wait(1.0)
    lab.reset_stop()
    lab.drive(0.3)
    lab.wait(9.0, lambda: lab.last.get('/safety/stopped', False))
    lab.wait(1.0)
    x, y, direction, z, lean = lab.true['robot']
    lab.let_go()
    wheels = min(to_floor((x, y, direction), 0.0, side)[1]
                 for side in (HALF_WIDTH, -HALF_WIDTH)) + 1.5
    result = (f'{abs(math.degrees(angle)):.0f} degrees: '
              f'nearest wheel {1000 * wheels:.0f} mm from the edge')
    stopped = lab.last.get('/safety/stopped', False)
    if wheels < 0.0 or z < -0.02 or lean > 0.1:
        return False, result, 'a wheel went over the edge'
    return stopped, result, '' if stopped else lab.last.get('/safety/status', '')


def test_bump(lab, run):
    """Drive into a low kerb that only the bumper can feel."""
    if lab.new:
        lab.add_box('kerb', (0.2, 1.2, 0.07), 1.5, -0.5)
        lab.put('owner', -1.0, 3.0)
    lab.put('robot', random.uniform(0.0, 0.5), -0.5, random.uniform(-0.3, 0.3))
    lab.wait(1.0)
    lab.reset_stop()
    lab.drive(0.3)
    if not lab.wait(9.0, lambda: lab.last.get('/bumper', False)):
        return False, 'no bump', 'the bumper felt nothing'
    hit = lab.now()
    stopped = lab.wait(2.0, lambda: lab.wheel_speed < 0.01)
    result = f'stopped {lab.now() - hit:.2f} s after the bump'
    lab.wait(1.0)
    place = lab.true['robot']
    lab.drive(-0.3)
    lab.wait(2.0)
    if not stopped:
        return False, result, 'did not stop'
    if distance(place, lab.true['robot']) < 0.03:
        return False, result, 'could not back away'
    return True, result + ', and backed away', ''


def test_search(lab, run):
    """Let the owner disappear to one side. The robot must find them again."""
    if not lab.start_again(robot=(4.8, 1.5, 0.0)):
        return False, 'did not start', 'the owner was not recognised'
    lab.tell('follow')
    lab.wait(1.5)
    away = math.radians(random.uniform(60, 300))
    lab.put('owner', *to_floor(lab.true['robot'], 1.6 * math.cos(away), 1.6 * math.sin(away)))
    gone = lab.now()
    lost = lab.wait(3.0, lambda: lab.state() == 'OWNER_LOST')
    found = lab.wait(25.0, lambda: lab.state() == 'FOLLOWING')
    side = math.degrees(shortest(away))
    result = f'owner at {side:+.0f} degrees, found after {lab.now() - gone:.1f} s'
    return lost and found, result, '' if found else f'gave up: {lab.state()}'


def test_lifted(lab, run):
    """Lean the robot over, as when it falls or someone picks it up."""
    lab.put('robot', 0.0, -0.5)
    lab.wait(1.0)
    lab.reset_stop()
    lab.drive(0.2)
    lab.wait(1.0)
    if not lab.drives():
        return False, 'did not start', 'was not driving'
    lab.put('robot', 0.5, -0.5, z=0.25, roll=random.choice((-1, 1)) * random.uniform(0.6, 1.2))
    noticed = lab.wait(2.0, lambda: 'tilted' in lab.last.get('/safety/status', ''))
    return noticed, lab.last.get('/safety/status', ''), '' if noticed else 'did not notice'


PROGRAMS = ('safety_node', 'follow_node', 'decision_node', 'predict_owner', 'find_owner')


def test_freeze(lab, run):
    """Freeze one of the programs that it needs to follow. It must stop by itself."""
    program = PROGRAMS[run % len(PROGRAMS)]
    if not lab.start_again():
        return False, 'did not start', 'the owner was not recognised'
    lab.tell('follow')
    lab.wait(1.0)
    lab.do('owner', '7,0')
    if not lab.wait(15.0, lambda: lab.wheel_speed > 0.2):
        return False, 'did not start', 'the robot did not follow'
    lab.freeze(program)
    frozen = lab.now()
    stopped = lab.wait(5.0, lambda: lab.wheel_speed < 0.01)
    took = lab.now() - frozen
    lab.wait(1.0)
    stopped = stopped and lab.wheel_speed < 0.01
    lab.freeze(program, frozen=False)
    if not stopped:
        return False, program, 'went on driving'
    good = took <= 1.5
    return good, f'{program}: stopped in {took:.2f} s', '' if good else 'too slow'


def test_battery(lab, run):
    """Run the battery down to the warning, and then to the cut-off."""
    lab.start_again()
    lab.tell('follow')
    lab.wait(2.0)
    lab.do('owner', '4.5,0')
    low = lab.wait(60.0, lambda: lab.state() == 'IDLE')
    volts = lab.last['/battery'].voltage
    return (low and volts < 10.9, f'stopped following at {volts:.2f} V',
            '' if low else 'kept following')


# name: (runs, how many must pass, options of the simulation, the test)
TESTS = {
    'stop': (20, 20, 'mode:=drive camera:=pretend', test_stop),
    'unplug': (10, 10, 'mode:=drive camera:=pretend', test_unplug),
    'following': (20, 18, '', test_following),
    'park': (12, 11, 'place:=park', test_following),
    'crossing': (20, 19, 'place:=park visitor:=still', test_crossing),
    'distance': (20, 20, 'start:=false', test_distance),
    'obstacles': (20, 20, 'place:=park', test_obstacles),
    'gestures': (60, 54, 'start:=false', test_gestures),
    'edges': (20, 20, 'place:=park mode:=drive camera:=pretend', test_edges),
    'bump': (10, 10, 'mode:=drive camera:=pretend', test_bump),
    'search': (10, 9, '', test_search),
    'lifted': (5, 5, 'mode:=drive camera:=pretend', test_lifted),
    'freeze': (10, 10, '', test_freeze),
    'battery': (1, 1, 'battery:=5.15', test_battery),
}


def free_world(number=0):
    """
    Return (number, file) of a world that no other test uses now.

    Two tests with the same number would hear each other's robots. It's taken
    for as long as the file is open.
    """
    file = open(f'/tmp/companion_trials_{number}.lock', 'w')
    try:
        fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        file.close()
        return free_world(number + 1)
    return number, file


def run_test(name, first, runs, window, look_time, extra):
    """Do the runs of one test, and print how many passed."""
    usual, target, options, test = TESTS[name]
    runs = runs or max(1, usual - first + 1)
    options = options.split() + extra
    place = 'park' if 'place:=park' in options else 'home'
    folder = os.path.expanduser('~/sathi_data/trials')
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, datetime.now().strftime('%Y-%m-%d_%H-%M-%S_') + name
                        + (f'_from_{first}' if first > 1 else ''))
    world, taken = free_world()
    os.environ['ROS_DOMAIN_ID'] = str(70 + world)
    os.environ['GZ_PARTITION'] = f'trials_{world}'
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = os.path.join(
        get_package_share_directory('companion_robot'), 'config', 'fastdds.xml')
    with open(path + '.log', 'w') as log:
        simulation = subprocess.Popen(
            ['ros2', 'launch', 'companion_robot', 'sim.launch.py', 'owner:=still', 'web:=false',
             'rviz:=false', f'gui:={str(window).lower()}'] + options,
            stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    lab, passed = Lab(place), 0
    lab.session = simulation.pid
    try:
        with open(path + '.csv', 'w', newline='') as file:
            table = csv.writer(file)
            table.writerow(FIELDS)
            start = time.monotonic()
            while not {'robot', 'owner'} <= set(lab.true) and time.monotonic() < start + 60:
                rclpy.spin_once(lab, timeout_sec=0.1)
            lab.wait(4.0)
            label = name
            if look_time:
                lab.set_option('find_owner', 'look_time', look_time)
                lab.fresh += look_time
                label += f', {look_time} s per picture'
            for run in range(first, first + runs):
                random.seed(f'{name} {run}')        # the same runs every time
                lab.speed, lab.details = 0.0, []
                good, result, reason = test(lab, run)
                lab.new = False
                passed += good
                table.writerow([label, run, datetime.now().isoformat(' ', 'seconds'), place,
                                LIGHT, lab.speed, 'yes' if good else 'no', result, reason])
                file.flush()
                if not good:
                    lab.save_details(f'{path}_run_{run}.csv')
                print(f'{name} {run:2} {"passed" if good else "FAILED"}: {result}'
                      + (f' ({reason})' if reason else ''), flush=True)
    finally:
        os.killpg(simulation.pid, signal.SIGINT)
        try:
            simulation.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(simulation.pid, signal.SIGKILL)
        taken.close()
    print(f'{name}: {passed} of {runs} passed. Target: {target} of {usual}\n{path}.csv',
          flush=True)


def main():
    """Read the command line, and run one test."""
    parser = argparse.ArgumentParser(prog='trials', description=__doc__.split('\n')[1])
    parser.add_argument('test', nargs='?', choices=TESTS)
    parser.add_argument('--first', type=int, default=1, help='the number of the first run')
    parser.add_argument('--runs', type=int, help='how many runs')
    parser.add_argument('--window', action='store_true', help='show it in Gazebo')
    parser.add_argument('--look-time', type=float, default=0.0,
                        help='seconds for each picture, to try out a slower computer')
    arguments, extra = parser.parse_known_args()
    if arguments.test is None:
        for name, (runs, target, options, test) in TESTS.items():
            where = 'park' if 'place:=park' in options else 'home'
            print(f'{name:10} {runs:2} runs in the {where}. {test.__doc__}')
        return
    try:
        run_test(arguments.test, arguments.first, arguments.runs, arguments.window,
                 arguments.look_time, extra)
    except KeyboardInterrupt:
        print('stopped')
    sys.stdout.flush()
    os._exit(0)     # the rest of ROS is gone, and leaving politely can hang


if __name__ == '__main__':
    main()
