"""
Stand in for the ESP32, in simulation only. It keeps the rules of TOPICS.md.

It turns the simulated wires (/sim/...) into the topics of the real board, and it has the
last word on the motors and the lock.

/box/unlock true:  the lock opens. People lift and close the lid by hand (street_life.py).
/box/unlock false: it waits until the lid is closed, then the lock shuts.
/box/unlocked stays true until the lid is closed and the lock is shut.
"""
import math

from delivery_robot.board_rules import Guard
from delivery_robot.common import ROBOT, run
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan, Range
from std_msgs.msg import Bool, Float64, String

PERIOD = 0.02           # seconds between two motor commands
TOO_CLOSE = 0.15        # metres
SONAR_TIMEOUT = 0.5     # seconds
NO_FLOOR = ROBOT['edge_z'] + 0.03
CLICK = 0.003           # metres that the bumper slides before its switch clicks
LID_SHUT = 0.04         # radians: the lid switch clicks
LOCK_OPEN = 1.5
SIDES = ('left', 'front', 'right')
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')


class VirtualEsp32(Node):
    def __init__(self):
        super().__init__('virtual_esp32')
        self.guard = Guard()        # the same rules as in the real board's rules.h
        self.echo, self.echo_time = dict.fromkeys(SIDES, math.inf), dict.fromkeys(SIDES)
        self.no_floor = dict.fromkeys(CORNERS, False)
        self.bumped = False
        self.lid = None
        self.status, self.told = None, None

        self.motors = self.create_publisher(Twist, '/sim/motors', 10)
        self.lock_servo = self.create_publisher(Float64, '/sim/lock', 10)
        self.imu = self.create_publisher(Imu, '/imu', 10)
        self.bumper = self.create_publisher(Bool, '/bumper', 10)
        self.box = self.create_publisher(Bool, '/box/unlocked', 10)
        self.board = self.create_publisher(String, '/board/status', 10)
        self.sonars, self.edges = {}, {}
        for side in SIDES:
            self.sonars[side] = self.create_publisher(Range, '/sonar/' + side, 10)
            self.create_subscription(LaserScan, '/sim/sonar/' + side,
                                     lambda m, side=side: self.on_sonar(side, m), qos_profile_sensor_data)
        for corner in CORNERS:
            self.edges[corner] = self.create_publisher(Bool, '/edge/' + corner, 10)
            self.create_subscription(LaserScan, '/sim/edge/' + corner,
                                     lambda m, corner=corner: self.on_edge(corner, m), qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Bool, '/box/unlock', self.on_unlock, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Imu, '/sim/imu', self.on_imu, qos_profile_sensor_data)
        self.create_timer(PERIOD, self.drive)
        self.create_timer(0.1, self.work_box)
        self.create_timer(0.5, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_command(self, msg):
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            return
        self.guard.command(msg.linear.x, msg.angular.z, self.now())

    def on_sonar(self, side, msg):
        echo = Range(radiation_type=Range.ULTRASOUND, field_of_view=msg.angle_max - msg.angle_min,
                     min_range=msg.range_min, max_range=msg.range_max)
        echo.header.stamp, echo.header.frame_id = msg.header.stamp, 'sonar_' + side
        echo.range = min((r for r in msg.ranges if math.isfinite(r)), default=math.inf)
        self.echo[side], self.echo_time[side] = echo.range, self.now()
        self.sonars[side].publish(echo)

    def on_edge(self, corner, msg):
        self.no_floor[corner] = min(msg.ranges) > NO_FLOOR
        self.edges[corner].publish(Bool(data=self.no_floor[corner]))

    def on_joints(self, msg):
        joint = dict(zip(msg.name, zip(msg.position, msg.velocity)))
        self.bumped = any(joint.get(f'bumper_{s}_joint', (0,))[0] > CLICK for s in ('left', 'right'))
        self.lid = joint.get('lid_joint', (self.lid,))[0]
        self.bumper.publish(Bool(data=self.bumped))

    def on_imu(self, msg):
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0    # the real gyro module gives no orientation
        self.imu.publish(msg)

    def drive(self):
        """Give the motors their speed, 50 times per second."""
        now, sense = self.now(), self.guard.sense
        sense('bumper', self.bumped)
        sense('front edge', self.no_floor['front_left'] or self.no_floor['front_right'])
        sense('rear edge', self.no_floor['rear_left'] or self.no_floor['rear_right'])
        silent = any(t is None or now - t > SONAR_TIMEOUT for t in self.echo_time.values())
        sense('sonar silent', silent)
        sense('too close', not silent and min(self.echo.values()) < TOO_CLOSE)
        if self.lid is not None:
            self.guard.lid(self.lid < LID_SHUT, now)
        power = Twist()
        power.linear.x, power.angular.z = self.guard.update(now)
        self.motors.publish(power)
        status = self.guard.status(now)
        if status != self.status:
            self.status = status
            self.get_logger().info('board: ' + status)
            self.board.publish(String(data=status))

    def on_unlock(self, msg):
        """Open or lock the box. It never opens while the robot drives."""
        if not self.guard.box(msg.data, self.now()):
            self.get_logger().warn('box: refused, the robot is driving')

    def work_box(self):
        """Move the lock, and tell at once when the box is open or locked."""
        self.lock_servo.publish(Float64(data=0.0 if self.guard.lock_shut else LOCK_OPEN))
        if self.guard.box_open != self.told:
            self.told = self.guard.box_open
            self.box.publish(Bool(data=self.told))
            self.get_logger().info('box: ' + ('open' if self.told else 'locked'))

    def report(self):
        self.box.publish(Bool(data=self.guard.box_open))
        self.board.publish(String(data=self.status or 'starting'))


def main():
    run(VirtualEsp32)
