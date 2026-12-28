"""
The only node that publishes /cmd_vel.

It takes the wanted speed from /cmd_vel_raw and lowers it when something is
in the way. It stops when commands or sensor data stop. A value that is not a
number (NaN) doesn't count as data.

After the stop button, a bump, an edge or a fall it stays stopped until
someone calls /reset_stop.
"""
import math

from companion_robot.common import (
    FRONT_X, HALF_WIDTH, REAR_X, run, scan_points, to_robot, turn_points)
from geometry_msgs.msg import Twist
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

COMMAND_TIMEOUT = 0.5   # seconds without a command before it stops
SENSOR_TIMEOUT = 1.0    # seconds without sensor data before it stops
STOP_GAP = 0.40         # metres: closer than this, it stops
SLOW_GAP = 0.90         # metres: closer than this, it slows down
PATH = HALF_WIDTH + 0.05    # metres: half the width that it needs to drive
ROOM = 0.03             # metres to keep free round the body while turning
TOO_TILTED = 0.26       # radians, 15 degrees: it is falling or being lifted
SONARS = {              # where each ultrasonic sensor sits (x, y), and its direction
    'left': (0.125, 0.085, 0.175),
    'front': (0.136, 0.0, 0.0),
    'right': (0.125, -0.085, -0.175),
}
BEAM = 0.26             # radians: half the width of an ultrasonic beam
SAME = 0.12             # metres: this near, two sensors mean the same thing
WAITING = 'waiting: something is in the way'

# What each reason to stay stopped still allows
BACK_ONLY = ('bumper', 'front edge')
AHEAD_ONLY = ('rear edge',)


def speed_factor(gap):
    """Return 0 (stop) to 1 (full speed) for the free space ahead."""
    return max(0.0, min(1.0, (gap - STOP_GAP) / (SLOW_GAP - STOP_GAP)))


def is_blocked(gap):
    """Return True if this little free space ahead stops the robot, or nearly."""
    return speed_factor(gap) < 0.1


def free_space(points):
    """Return the free metres (ahead, behind) in the robot's own path."""
    x = points[np.abs(points[:, 1]) < PATH, 0]
    ahead, behind = x[x > FRONT_X] - FRONT_X, REAR_X - x[x < REAR_X]
    return (float(ahead.min()) if ahead.size else math.inf,
            float(behind.min()) if behind.size else math.inf)


def lidar_sees(points, side, echo):
    """
    Return True if the LiDAR sees what an ultrasonic sensor feels.

    An echo tells how far away a thing is, but not where in the wide beam.
    """
    ahead, left = to_robot(SONARS[side], points[:, 0], points[:, 1])
    in_beam = np.abs(np.arctan2(left, ahead)) < BEAM + 0.1
    return bool((in_beam & (np.abs(np.hypot(ahead, left) - echo) < SAME)).any())


def touches(points, room):
    """Return which points are inside the robot's body, plus some room."""
    return ((points[:, 0] > REAR_X - room) & (points[:, 0] < FRONT_X + room)
            & (np.abs(points[:, 1]) < HALF_WIDTH + room))


def may_turn(points, side):
    """
    Return False if the body would hit something while it turns.

    side is 1 for left and -1 for right. The tail swings out furthest.
    """
    already = touches(points, ROOM)
    for angle in (0.1, 0.2, 0.3):
        later = turn_points(points, side * angle)
        if (touches(later, 0.0) | (touches(later, ROOM) & ~already)).any():
            return False
    return True


def lean(up):
    """
    Return how far the robot leans over, in radians. Level is 0.

    up is the pull of gravity that the gyro module measures, along its own
    x, y and z.
    """
    size = float(np.linalg.norm(up))
    return math.acos(max(-1.0, min(1.0, up[2] / size))) if size > 1.0 else 0.0


class SafetyNode(Node):
    """Check every speed command before it reaches the motors."""

    def __init__(self):
        super().__init__('safety_node')
        self.command = Twist()
        self.command_time = None
        self.times = dict.fromkeys(('scan', *SONARS))
        self.points = np.empty((0, 2))
        self.up = np.array([0.0, 0.0, 9.8])     # gravity, smoothed
        self.sonar = dict.fromkeys(SONARS, math.inf)
        self.dangers = {}           # what the sensors say now: name -> True
        self.stopped = None         # the reason, until /reset_stop
        self.reason = None

        self.create_subscription(Twist, '/cmd_vel_raw', self.on_command, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        for side in self.sonar:
            self.create_subscription(
                Range, '/sonar/' + side,
                lambda msg, side=side: self.on_sonar(side, msg), qos_profile_sensor_data)
        for topic, name in (('/estop', 'stop button'), ('/bumper', 'bumper'),
                            ('/edge/front_left', 'front edge'),
                            ('/edge/front_right', 'front edge'),
                            ('/edge/rear_left', 'rear edge'),
                            ('/edge/rear_right', 'rear edge')):
            self.create_subscription(
                Bool, topic,
                lambda msg, topic=topic, name=name: self.on_danger(topic, name, msg.data), 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_service(Trigger, '/stop', self.on_stop)
        self.create_service(Trigger, '/reset_stop', self.on_reset)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.is_stopped = self.create_publisher(Bool, '/safety/stopped', 10)
        self.status = self.create_publisher(String, '/safety/status', 10)
        self.create_timer(0.05, self.update)
        self.create_timer(0.2, self.report)

    def on_command(self, msg):
        """Remember the wanted speed."""
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.command = msg
            self.command_time = self.get_clock().now()

    def on_scan(self, msg):
        """Remember what the LiDAR sees. One that sees nothing at all is covered or broken."""
        self.points = scan_points(msg)
        if len(self.points):
            self.times['scan'] = self.get_clock().now()

    def on_sonar(self, side, msg):
        """Remember the distance to low things, which the LiDAR looks over."""
        if not math.isnan(msg.range):
            self.sonar[side] = msg.range
            self.times[side] = self.get_clock().now()

    def on_danger(self, topic, name, active):
        """Stop at once. The danger going away does not start it again."""
        self.dangers[topic] = active
        if active:
            self.stop(name)

    def on_imu(self, msg):
        """Stop when the robot leans over."""
        a = msg.linear_acceleration
        pull = np.array([a.x, a.y, a.z])
        if np.isfinite(pull).all():
            self.up += 0.2 * (pull - self.up)
            self.on_danger('/imu', 'tilted', lean(self.up) > TOO_TILTED)

    def on_stop(self, request, response):
        """Stop because a person or a program asks for it."""
        self.stop('stop command')
        response.success = True
        return response

    def on_reset(self, request, response):
        """Allow driving again, but only once the danger is gone."""
        active = sorted(topic for topic, on in self.dangers.items() if on)
        response.success = not active
        if response.success:
            self.stopped = None
            self.command_time = None    # wait for a new command
            response.message = 'Ready to drive'
        else:
            response.message = 'Not yet, still active: ' + ', '.join(active)
        return response

    def stop(self, name):
        """Stay stopped until someone resets it. The stop button wins."""
        if self.stopped is None or name in ('stop button', 'stop command', 'tilted'):
            self.stopped = name

    def too_old(self, stamp, limit):
        """Return True if nothing came within the limit, in seconds."""
        if stamp is None:
            return True
        return (self.get_clock().now() - stamp).nanoseconds / 1e9 > limit

    def check(self, forward, turning):
        """Return the safe (forward, turning) speeds, and the reason."""
        if self.stopped is not None:
            reason = f'stopped: {self.stopped}. ' + (
                'Take the robot away from it first' if any(self.dangers.values())
                else 'Reset it to drive again')
            if self.stopped in BACK_ONLY:
                forward = min(forward, 0.0)
            elif self.stopped in AHEAD_ONLY:
                forward = max(forward, 0.0)
            else:
                forward = 0.0
            turning = 0.0
        else:
            reason = 'driving' if forward or turning else 'standing still'
        if self.too_old(self.command_time, COMMAND_TIMEOUT):
            return 0.0, 0.0, reason if self.stopped else 'waiting: no command'
        old = [name for name, stamp in self.times.items()
               if self.too_old(stamp, SENSOR_TIMEOUT)]
        if old:
            return 0.0, 0.0, 'stopped: no data from ' + ', '.join(old)

        ahead, behind = free_space(self.points)
        for side, echo in self.sonar.items():
            # The side sensors also feel things beside the path. The LiDAR knows
            # where those are, except the low ones: they could be in the path
            if side == 'front' or not lidar_sees(self.points, side, echo):
                ahead = min(ahead, echo)
        gap = ahead if forward > 0 else behind
        if forward and is_blocked(gap):
            reason = WAITING
        forward *= speed_factor(gap)
        if turning and not may_turn(self.points, math.copysign(1, turning)):
            turning = 0.0
            reason = 'waiting: no room to turn'
        return forward, turning, reason

    def update(self):
        """Publish a safe speed, 20 times per second."""
        safe = Twist()
        safe.linear.x, safe.angular.z, reason = self.check(
            self.command.linear.x, self.command.angular.z)
        self.publisher.publish(safe)
        if reason != self.reason:
            self.reason = reason
            self.get_logger().info(reason)
            self.report()

    def report(self):
        """Tell the other programs whether the robot may drive."""
        self.is_stopped.publish(Bool(data=self.stopped is not None))
        self.status.publish(String(data=self.reason or 'starting'))


def main():
    """Run the node until Ctrl+C."""
    run(SafetyNode)


if __name__ == '__main__':
    main()
