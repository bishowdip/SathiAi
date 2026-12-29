"""
Test whole deliveries by itself, through the web page like real people. In simulation only.

ros2 run delivery_robot trials --ros-args -p doors:=2,1,3 -p file:=/tmp/trials.csv
It also tries things that must NOT open the box: a wrong link, and the right link while driving.
"""
import csv
import json
import math
import threading
import time
from urllib.request import Request, urlopen

from delivery_robot.common import body_distance, heading, ROBOT, run, seconds, STREET, to_robot
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Gazebo
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState

URL = 'http://localhost:6081'
FIELDS = ['door', 'result', 'seconds', 'cm_from_mark', 'cm_place_error', 'closest_person_cm', 'closest_car_cm',
          'waited_person', 'waited_crossing', 'wrong_link', 'while_driving', 'second_unlock', 'home_cm', 'lid_at_door', 'lid_max_driving', 'parcel']


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    with urlopen(Request(URL + path, data, {'Content-Type': 'application/json'}), timeout=10) as reply:
        return json.load(reply)


class Trials(Node):
    def __init__(self):
        super().__init__('trials')
        self.doors = str(self.declare_parameter('doors', '2,1,3', ParameterDescriptor(dynamic_typing=True)).value).split(',')
        self.file = self.declare_parameter('file', '/tmp/trials.csv').value
        self.robot, self.speed, self.time = None, 0.0, 0.0
        self.closest = {'walker': 99.0, 'car': 99.0}
        self.create_subscription(Odometry, '/sim/robot', self.on_robot, 10)
        for name in self.closest:
            self.create_subscription(Odometry, '/sim/' + name, lambda m, n=name: self.on_other(n, m), 10)
        self.lid, self.lid_driving, self.parcel = 0.0, 0.0, None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.places = Gazebo()
        self.places.subscribe(Pose_V, '/world/street/dynamic_pose/info', self.on_poses)
        threading.Thread(target=self.work, daemon=True).start()

    def on_robot(self, msg):
        p = msg.pose.pose
        self.robot, self.time = (p.position.x, p.position.y, heading(p.orientation)), seconds(msg.header.stamp)
        self.speed = math.hypot(msg.twist.twist.linear.x, 0.3 * msg.twist.twist.angular.z)

    def on_joints(self, msg):
        if 'lid_joint' in msg.name:
            self.lid = msg.position[msg.name.index('lid_joint')]
            if self.speed > 0.03:
                self.lid_driving = max(self.lid_driving, self.lid)

    def on_poses(self, msg):
        for pose in msg.pose:
            if pose.name == 'parcel':
                self.parcel = (pose.position.x, pose.position.y, pose.position.z)

    def parcel_in_box(self):
        """Say where the parcel really is, not what the programs believe."""
        if self.parcel is None:         # Gazebo has not said anything about it yet
            return False
        x, y = to_robot(self.robot, np.array([self.parcel[:2]]))[0]
        return abs(x - ROBOT['box_x']) < ROBOT['box_length'] / 2 and abs(y) < ROBOT['box_width'] / 2 \
            and self.parcel[2] > ROBOT['deck_z']

    def parcel_moves(self, into_box):
        """Wait until the hands have put the parcel in, or taken it out. Return False if they don't."""
        end = self.time + 15        # the first time can take a while on a slow computer
        while self.parcel_in_box() != into_box and self.time < end:
            time.sleep(0.1)
        return self.parcel_in_box() == into_box

    def lid_up(self):
        end = self.time + 15
        while self.lid < 1.3:
            if self.time > end:
                raise RuntimeError('the lid did not open')
            time.sleep(0.1)

    def on_other(self, name, msg):
        """Measure the gap between the robot's outline and the person or car, only while the robot moves."""
        if self.robot is None or self.speed < 0.03:
            return
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        size = [(0, 0)] if name == 'walker' else [(sx * 0.23, dy) for sx in (-1, 1) for dy in
                                                  (-0.43, -0.2, 0.0, 0.2, 0.43)]
        gap = float(body_distance(to_robot(self.robot, np.array([(x + a, y + b) for a, b in size], float))).min())
        self.closest[name] = min(self.closest[name], gap - (0.15 if name == 'walker' else 0.0))

    def until(self, *states, limit=400):
        """Wait until the robot is in one of these states. Remember what it waited for on the way."""
        end = self.time + limit
        while self.time < end:
            s = call('/api/state')
            if s.get('state') == 'HOLDING':
                self.seen.add(s['drive'])
            if s.get('state') in states:
                return s
            time.sleep(0.15)
        raise TimeoutError(f"still {s.get('state')}: {s.get('note')}")

    def deliver(self, door):
        self.seen, row = set(), {'door': door}
        self.closest, self.lid_driving = dict.fromkeys(self.closest, 99.0), 0.0
        self.until('WAITING')
        start = self.time
        order = call('/api/order', {'door': door, 'name': 'Test'})
        self.until('LOADING')
        self.lid_up()
        if not self.parcel_moves(into_box=True):
            raise RuntimeError('the parcel is not in the box')
        time.sleep(1)
        call('/api/shop', {'do': 'go'})
        self.until('DRIVING')
        row['while_driving'] = 'OPENED' if call('/api/unlock', {'token': order['token']})['ok'] else 'refused'
        self.until('ARRIVED', 'NEEDS_HELP')
        s = call('/api/state')
        if s['state'] == 'NEEDS_HELP':
            raise TimeoutError(s['note'])
        row['cm_from_mark'] = round(100 * math.dist(self.robot[:2], STREET['doors'][door]['mark']), 1)
        row['cm_place_error'] = round(100 * math.dist(self.robot[:2], s['place'][:2]), 1)
        row['wrong_link'] = 'OPENED' if call('/api/unlock', {'token': 'wrong'})['ok'] else 'refused'
        time.sleep(3)
        if not call('/api/unlock', {'token': order['token']})['ok']:
            raise RuntimeError('the right link did not open the box')
        if not self.parcel_in_box():
            raise RuntimeError('the parcel was lost on the way')
        self.until('OPEN')
        self.lid_up()
        row['lid_at_door'] = round(math.degrees(self.lid))
        row['parcel'] = 'taken out' if self.parcel_moves(into_box=False) else 'still in box'
        time.sleep(1)
        call('/api/close', {'token': order['token']})
        self.until('RETURNING', 'HOLDING')
        row['second_unlock'] = 'OPENED' if call('/api/unlock', {'token': order['token']})['ok'] else 'refused'
        self.until('WAITING')
        row['lid_max_driving'] = round(math.degrees(self.lid_driving), 1)
        row.update(result='delivered', seconds=round(self.time - start), home_cm=round(100 * math.hypot(*self.robot[:2]), 1))
        return row

    def work(self):
        while self.robot is None:
            time.sleep(0.2)
        rows = []
        for door in self.doors:
            try:
                row = self.deliver(door)
            except Exception as error:      # a failed run goes into the table too
                row = {'door': door, 'result': f'FAILED: {error}'}
            row.update(closest_person_cm=round(100 * self.closest['walker']), closest_car_cm=round(100 * self.closest['car']),
                       waited_person='waiting for a person' in self.seen, waited_crossing='waiting at the crossing' in self.seen)
            rows.append(row)
            print(row, flush=True)
            with open(self.file, 'w', newline='') as out:
                table = csv.DictWriter(out, FIELDS)
                table.writeheader()
                table.writerows(rows)
            if row['result'] != 'delivered':
                break
        print('TRIALS DONE', flush=True)


def main():
    run(Trials)
