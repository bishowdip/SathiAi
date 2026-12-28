"""
The Safety agent. The only program that publishes /cmd_vel.

It takes the wanted speed from /cmd_vel_raw, slows it down near things, and stops when commands
or sensors go silent. After a bump, an edge, a tilt or the Stop button it stays stopped until a
person calls /reset_stop. Based on the group's earlier safety_node.py.
"""
import math

from delivery_robot.common import FRONT_X, HALF_WIDTH, REAR_X, ROBOT, run, scan_points
from geometry_msgs.msg import Twist
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

COMMAND_TIMEOUT = 0.5
SENSOR_TIMEOUT = 1.0
# Metres: stop when closer, slow down when closer. The heavy real robot needs more
STOP_GAP, SLOW_GAP = ROBOT.get('stop_gap', 0.25), ROBOT.get('slow_gap', 0.70)
PATH = HALF_WIDTH + 0.04
BEAM = 0.36                         # radians: half the ultrasonic beam, and a bit more
TOO_TILTED = 0.26                   # radians, 15 degrees
DANGERS = {'/bumper': 'bumper', '/edge/front_left': 'front edge', '/edge/front_right': 'front edge',
           '/edge/rear_left': 'rear edge', '/edge/rear_right': 'rear edge', '/estop': 'red button',
           '/wheels/fault': 'the wheels are stuck or too fast'}


def speed_factor(gap):
    """Return 0 (stop) to 1 (full speed) for the free metres ahead."""
    return max(0.0, min(1.0, (gap - STOP_GAP) / (SLOW_GAP - STOP_GAP)))


def free_space(points):
    """Return the free metres (ahead, behind) in the robot's own path."""
    x = points[np.abs(points[:, 1]) < PATH, 0]
    ahead, behind = x[x > FRONT_X] - FRONT_X, REAR_X - x[x < REAR_X]
    return (float(ahead.min()) if ahead.size else math.inf, float(behind.min()) if behind.size else math.inf)


def lidar_sees(points, echo):
    """
    Return True if the lidar also sees the thing that the front ultrasonic sensor feels.

    An echo says how far away a thing is, but not where in the wide beam. The lidar knows where.
    """
    x, y = points[:, 0] - ROBOT['sonar_x'], points[:, 1]
    return bool(((np.abs(np.arctan2(y, x)) < BEAM) & (np.abs(np.hypot(x, y) - echo) < 0.12)).any())


class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety_node')
        self.command, self.command_time = (0.0, 0.0), None
        self.points = np.empty((0, 2))
        self.times = dict.fromkeys(('lidar', 'left', 'front', 'right'))
        self.echo = math.inf
        self.up = np.array([0.0, 0.0, 9.8])
        self.active = {}
        self.stopped = None         # the reason, until /reset_stop
        self.reason = None
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_command, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        for side in ('left', 'front', 'right'):
            self.create_subscription(Range, '/sonar/' + side,
                                     lambda m, side=side: self.on_sonar(side, m), qos_profile_sensor_data)
        for topic in DANGERS:
            self.create_subscription(Bool, topic, lambda m, topic=topic: self.on_danger(topic, m.data), 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_service(Trigger, '/stop', self.on_stop)
        self.create_service(Trigger, '/reset_stop', self.on_reset)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/safety/status', 10)
        self.is_stopped = self.create_publisher(Bool, '/safety/stopped', 10)
        self.create_timer(0.05, self.update)
        self.create_timer(0.2, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_command(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.command, self.command_time = (msg.linear.x, msg.angular.z), self.now()

    def on_scan(self, msg):
        self.points = scan_points(msg)
        if len(self.points):
            self.times['lidar'] = self.now()

    def on_sonar(self, side, msg):
        if not math.isnan(msg.range):
            self.times[side] = self.now()
            if side == 'front':
                self.echo = msg.range

    def on_danger(self, topic, active):
        self.active[topic] = active
        if active and self.stopped is None:
            self.stopped = DANGERS.get(topic, 'tilted')

    def on_imu(self, msg):
        a = msg.linear_acceleration
        pull = np.array([a.x, a.y, a.z])
        if np.isfinite(pull).all():
            self.up += 0.2 * (pull - self.up)
            size = float(np.linalg.norm(self.up))
            lean = math.acos(max(-1.0, min(1.0, self.up[2] / size))) if size > 1 else 0.0
            self.on_danger('/imu', lean > TOO_TILTED)

    def on_stop(self, _, response):
        self.stopped = 'stop button on the page'
        response.success = True
        return response

    def on_reset(self, _, response):
        still = sorted(t for t, on in self.active.items() if on)
        response.success = not still
        response.message = 'Still active: ' + ', '.join(still) if still else 'Ready to drive'
        if not still:
            self.stopped, self.command_time = None, None
        return response

    def check(self, forward, turning):
        """Return the safe (forward, turning) speeds, and the reason."""
        now = self.now()
        reason = 'driving' if forward or turning else 'standing still'
        if self.stopped:
            reason = 'stopped: ' + self.stopped
            forward = {'bumper': min(forward, 0.0), 'front edge': min(forward, 0.0),
                       'rear edge': max(forward, 0.0)}.get(self.stopped, 0.0)
            turning = 0.0
        if self.command_time is None or now - self.command_time > COMMAND_TIMEOUT:
            return 0.0, 0.0, reason if self.stopped else 'no command'
        silent = [name for name, t in self.times.items() if t is None or now - t > SENSOR_TIMEOUT]
        if silent:
            return 0.0, 0.0, 'no data from ' + ', '.join(silent)
        ahead, behind = free_space(self.points)
        if forward > 0:
            # The ultrasonic sensor also feels low things that the lidar looks over
            echo = math.inf if lidar_sees(self.points, self.echo) else self.echo
            factor = min(speed_factor(ahead), speed_factor(echo))
            if factor < 0.1:
                reason, factor = 'waiting: something is in the way', 0.0
            forward *= factor
        elif forward < 0 and behind < 0.10:
            forward = 0.0
        return forward, turning, reason

    def update(self):
        safe = Twist()
        safe.linear.x, safe.angular.z, reason = self.check(*self.command)
        self.publisher.publish(safe)
        if reason != self.reason:
            self.reason = reason
            self.get_logger().info(reason)

    def report(self):
        self.is_stopped.publish(Bool(data=self.stopped is not None))
        self.status.publish(String(data=self.reason or 'starting'))


def main():
    run(SafetyNode)
