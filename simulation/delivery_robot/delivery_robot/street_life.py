"""
The street, in simulation only: a man who steps in front of the robot, a car on the road, and the hands of
the shop and the customer, who put the parcel in and take it out.

/sim/do: barrier_on, barrier_off (blocks the pavement), person (he walks across now)
"""
import json
import math

from delivery_robot.common import clamp, heading, KEEP, ROBOT, run, seconds, shortest, STREET
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

WALK, CAR = 0.5, 0.7        # m/s
STRIDE = 0.9                # metres in one full swing of the legs
CAR_SOUTH, CAR_NORTH = -2.15, 6.3
LID_OPEN = 1.65             # radians
BOX_FLOOR = ROBOT['deck_z'] + 0.05


class Person:
    """A man who follows a list of points. A number in the list means: stand still for so many seconds."""

    def __init__(self, node, name):
        self.at, self.plan, self.until, self.walked, self.last = None, [], None, 0.0, None
        self.speed = 0.0
        self.velocity = node.create_publisher(Twist, f'/sim/{name}/cmd_vel', 10)
        self.legs = [node.create_publisher(Float64, f'/sim/{name}/{j}', 10) for j in ('stride', 'stride_back')]
        node.create_subscription(Odometry, '/sim/' + name, self.on_place, 10)

    def on_place(self, msg):
        p, t = msg.pose.pose, seconds(msg.header.stamp)
        self.at = (p.position.x, p.position.y, heading(p.orientation))
        go = Twist()
        if self.plan:
            goal = self.plan[0]
            if isinstance(goal, (int, float)):
                self.until = self.until or t + goal
                if t > self.until:
                    self.plan.pop(0)
                    self.until = None
            elif math.dist(goal, self.at[:2]) < 0.08:
                self.plan.pop(0)
            else:
                error = shortest(math.atan2(goal[1] - self.at[1], goal[0] - self.at[0]) - self.at[2])
                go.angular.z = clamp(4 * error, -2.5, 2.5)
                go.linear.x = WALK if abs(error) < 0.4 else 0.0
        self.velocity.publish(go)
        if self.last and t > self.last[1]:
            step = min(math.dist(self.at[:2], self.last[0]), 0.1)
            self.walked += step
            self.speed += 0.2 * (step / (t - self.last[1]) - self.speed)
        self.last = (self.at[:2], t)
        swing = min(0.4, 0.9 * self.speed) * math.sin(2 * math.pi * self.walked / STRIDE)
        for leg, angle in zip(self.legs, (swing, -swing)):
            leg.publish(Float64(data=angle))


class StreetLife(Node):
    def __init__(self):
        super().__init__('street_life')
        self.lively = self.declare_parameter('lively', True).value
        self.walker, self.customer = Person(self, 'walker'), Person(self, 'customer')
        self.robot, self.car, self.state = None, None, {}
        self.car_goal, self.car_time, self.walk_time = None, 0.0, -99.0
        self.lid_time, self.parcel, self.served, self.came = None, 'shop', None, None
        self.car_motor = self.create_publisher(Twist, '/sim/car/cmd_vel', 10)
        self.mover = self.create_client(SetEntityPose, '/world/street/set_pose')
        self.create_subscription(Odometry, '/sim/robot', self.on_robot, 10)
        self.create_subscription(Odometry, '/sim/car', self.on_car, 10)
        self.create_subscription(String, '/delivery/state', lambda m: setattr(self, 'state', json.loads(m.data)), KEEP)
        self.lid, self.forced = 0.0, False
        self.hand = self.create_publisher(Float64, '/sim/lid', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(String, '/sim/do', self.on_do, 10)
        self.create_timer(0.1, self.live)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_robot(self, msg):
        p = msg.pose.pose
        self.robot = (p.position.x, p.position.y, heading(p.orientation), msg.twist.twist.linear.x)

    def on_joints(self, msg):
        if 'lid_joint' in msg.name:
            self.lid = msg.position[msg.name.index('lid_joint')]

    def on_car(self, msg):
        self.car = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def put(self, name, x, y, z=0.0, yaw=0.0):
        """Lift something and put it somewhere else."""
        wish = SetEntityPose.Request()
        wish.entity.name, wish.entity.type = name, Entity.MODEL
        wish.pose.position.x, wish.pose.position.y, wish.pose.position.z = float(x), float(y), float(z)
        wish.pose.orientation.z, wish.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.mover.call_async(wish)

    def on_do(self, msg):
        if msg.data == 'barrier_on':
            self.put('barrier', 3.6, 0.0, 0.25)
        elif msg.data == 'barrier_off':
            self.put('barrier', 3.0, 10.0, 0.25)
        elif msg.data in ('lid_up', 'lid_down'):     # someone breaks the lid open, or closes it again
            self.forced = msg.data == 'lid_up'
        elif msg.data == 'person':
            self.step_out()

    def step_out(self):
        """The man crosses the pavement, and stops in the middle for a moment."""
        if self.walker.at and not self.walker.plan:
            x, side = 3.1, -1.0 if self.walker.at[1] > 0 else 1.0
            self.walker.plan = [(x, 0.0), 3.0, (x, side)]
            self.walk_time = self.now()

    def live(self):
        if self.robot is None:
            return
        self.move_lid()
        self.move_parcel()
        self.visit_customer()
        if self.lively:
            x, y, _, speed = self.robot
            if abs(speed) > 0.1 and abs(y) < 0.9 and 1.2 < abs(x - 3.1) < 2.1 and self.now() - self.walk_time > 30:
                self.step_out()
            self.drive_car()

    def move_lid(self):
        """The shop or the customer lifts the lid when the lock is open, and closes it again by hand."""
        s = self.state
        up = s.get('unlocked') and not s.get('closing') and s.get('state') in ('LOADING', 'OPEN')
        self.hand.publish(Float64(data=LID_OPEN if up or self.forced else 0.0))

    def move_parcel(self):
        """The shop puts the parcel in, and the customer takes it out, 1.5 seconds after the lid is up."""
        x, y, yaw = self.robot[:3]
        state = self.state.get('state')
        # The hands only fit in when the lid is really up, whatever the programs say
        if self.lid > 1.3 and not self.state.get('closing') and state in ('LOADING', 'OPEN'):
            self.lid_time = self.lid_time or self.now()
        else:
            self.lid_time = None
        if self.lid_time and self.now() - self.lid_time > 1.5:
            if state == 'LOADING' and self.served != self.state['order']:
                self.served, self.parcel = self.state['order'], 'box'
                back = ROBOT['box_x']
                self.put('parcel', x + back * math.cos(yaw), y + back * math.sin(yaw), BOX_FLOOR + 0.035, yaw)
            elif state == 'OPEN' and self.parcel == 'box':
                self.parcel = 'customer'
                door = STREET['doors'][self.state['going']]['door']
                self.put('parcel', door[0] + 0.2 * math.cos(door[2]), door[1] + 0.2 * math.sin(door[2]), 0.035)

    def visit_customer(self):
        """The customer comes out of the door when the robot is there, and goes in again afterwards."""
        state, order = self.state.get('state'), self.state.get('order')
        door = STREET['doors'].get(self.state.get('going'))
        if state == 'ARRIVED' and door and self.came != order:
            self.came = order
            dx, dy, yaw = door['door']
            self.customer_door = (dx, dy)
            self.put('customer', dx + 0.1 * math.cos(yaw), dy + 0.1 * math.sin(yaw), 0, yaw)
            self.customer.plan = [0.5, tuple(door['customer'])]
        elif self.state.get('back') and self.came is not None:
            self.came = None
            self.customer.plan = [1.0, self.customer_door]
            self.leaving = self.now()
        elif self.came is None and getattr(self, 'leaving', None) and self.now() - self.leaving > 8:
            self.leaving = None
            self.customer.plan = []
            self.put('customer', -4, 8)
            self.put('parcel', -0.55, 0.6, 0.035)

    def drive_car(self):
        """The car goes up and down the road. It gives way to a robot that is already on the crossing."""
        if self.car is None:
            return
        x, y = self.robot[:2]
        now, go = self.now(), Twist()
        close = min(abs(x - 5.0), abs(x - 7.0)) < 1.5 and not 4.6 < x < 7.4
        if self.car_goal is None:
            if now - self.car_time > (6 if close else 25):
                self.car_goal = CAR_NORTH if self.car[1] < 2 else CAR_SOUTH
                self.put('car', 6.0, self.car[1], 0, math.copysign(math.pi / 2, self.car_goal - self.car[1]))
                self.car_time = now
        elif abs(self.car_goal - self.car[1]) < 0.1:
            self.car_goal, self.car_time = None, now
        elif now - self.car_time > 0.5:
            ahead = (y - self.car[1]) * math.copysign(1, self.car_goal - self.car[1])
            if not (4.6 < x < 7.4 and 0 < ahead < 1.6):
                go.linear.x = CAR
        self.car_motor.publish(go)


def main():
    run(StreetLife)
