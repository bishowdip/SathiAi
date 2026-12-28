"""
Stand in for the ESP32, in simulation only.

It does what the real board's program must do. It turns the raw sensor signals
into topics, and it has the last word on the motors: it stops them on its own
after a bump, at an edge, or when no commands arrive.

Topics that start with /sim are the simulator's own. On the real robot they
are wires.
"""
import math

from companion_robot.common import clamp, run
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, JointState, LaserScan, Range
from std_msgs.msg import Bool, String, UInt8

# Seconds without /cmd_vel before the motors stop. Then the wheels need another
# 0.2 s to come to rest, so it stands still within the 0.5 s of our safety rule.
COMMAND_TIMEOUT = 0.2
PERIOD = 0.02           # seconds between two motor commands
REPORT = 0.5            # seconds between two reports about the battery and the board
TOP_SPEED = 0.5         # m/s, about the most that the chosen motors can do
SLOW = 0.1              # m/s, to back away from a bump or an edge
SPEED_UP, BRAKE = 0.5, 1.5              # m/s per second: above 3.8 it tips over
TURN_UP, TURN_BRAKE = 2.0, 4.0          # rad/s per second
NO_FLOOR = 0.06         # metres: the floor is normally 0.033 below a sensor
CLICK = 0.003           # metres the bumper slides before its switches click

# Battery: 3S LiPo, 5000 mAh. The watts are estimates: measure the real ones.
CAPACITY = 55.5         # watt-hours
ELECTRONICS = 20.0      # watts for the Jetson, LiDAR, cameras and hub
MOTORS = 5.0            # watts more while the wheels turn
EMPTY = 10.5            # volts: the motors stop, to protect the battery
PERCENT = [0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
VOLTS = [9.8, 10.8, 11.1, 11.2, 11.3, 11.4, 11.5, 11.6, 11.9, 12.1, 12.3, 12.6]

SIDES = ('left', 'front', 'right')
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def motor_command(forward, turning, holds):
    """
    Return the (forward, turning) speeds that the motors really get.

    holds is the set of reasons to hold the robot back.
    """
    if holds & {'stop button', 'no command', 'battery empty'}:
        return 0.0, 0.0
    if holds:
        # Only straight away from the danger, and slowly
        fastest = 0.0 if holds & {'bumper', 'front edge'} else SLOW
        slowest = 0.0 if 'rear edge' in holds else -SLOW
        return clamp(forward, slowest, fastest), 0.0
    return clamp(forward, -TOP_SPEED, TOP_SPEED), turning


def ramp(speed, wanted, speed_up, brake):
    """Return the next speed on the way to the wanted one, without a jerk."""
    slower = abs(wanted) < abs(speed) or wanted * speed < 0
    step = (brake if slower else speed_up) * PERIOD
    return speed + clamp(wanted - speed, -step, step)


def volts(percent):
    """Return the voltage of a resting 3S LiPo at this charge."""
    return float(np.interp(percent, PERCENT, VOLTS))


class VirtualEsp32(Node):
    """Reads the simulated wires, and drives the simulated motors."""

    def __init__(self):
        super().__init__('virtual_esp32')
        self.charge = self.declare_parameter('battery', 100.0).value  # percent
        self.command = Twist()
        self.command_time = None
        self.last_tick = None
        self.speed = 0.0            # measured by the encoders
        self.motion = (0.0, 0.0)    # sent to the motors: forward, turning
        self.unplugged = False
        self.pressed = False        # the red stop button
        self.bumped = False
        self.no_floor = dict.fromkeys(CORNERS, False)
        self.status = None

        self.motors = self.create_publisher(Twist, '/sim/motors', 10)
        self.sonars = {}
        for side in SIDES:
            self.sonars[side] = self.create_publisher(Range, '/sonar/' + side, 10)
            self.create_subscription(
                LaserScan, '/sim/sonar/' + side,
                lambda msg, side=side: self.on_sonar(side, msg), qos_profile_sensor_data)
        self.edges = {}
        for corner in CORNERS:
            self.edges[corner] = self.create_publisher(Bool, '/edge/' + corner, 10)
            self.create_subscription(
                LaserScan, '/sim/edge/' + corner,
                lambda msg, corner=corner: self.on_edge(corner, msg), qos_profile_sensor_data)
        self.bumper = self.create_publisher(Bool, '/bumper', 10)
        self.estop = self.create_publisher(Bool, '/estop', 10)
        self.battery = self.create_publisher(BatteryState, '/battery', 10)
        self.board = self.create_publisher(String, '/board/status', 10)

        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(UInt8, '/beep', self.on_beep, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Bool, '/sim/stop_button', self.on_button, 10)
        self.create_subscription(Bool, '/sim/unplug', self.on_unplug, 10)
        self.create_timer(PERIOD, self.drive)
        self.create_timer(REPORT, self.measure_battery)

    def on_command(self, msg):
        """Remember the wanted speed, unless the USB cable is out."""
        if not self.unplugged:
            self.command = msg
            self.command_time = self.get_clock().now()

    def on_unplug(self, msg):
        """Pull out or put back the USB cable to the Jetson."""
        self.unplugged = msg.data

    def on_button(self, msg):
        """Press or release the red button. It cuts the motors' power."""
        self.pressed = msg.data
        self.estop.publish(Bool(data=self.pressed))

    def on_beep(self, msg):
        """Beep this many times."""
        self.get_logger().info('beep ' * msg.data)

    def on_sonar(self, side, msg):
        """Send on the nearest echo of an ultrasonic sensor."""
        echo = Range()
        echo.header.stamp = msg.header.stamp
        echo.header.frame_id = 'sonar_' + side
        echo.radiation_type = Range.ULTRASOUND
        echo.field_of_view = msg.angle_max - msg.angle_min
        echo.min_range, echo.max_range = msg.range_min, msg.range_max
        echo.range = min((r for r in msg.ranges if math.isfinite(r)), default=math.inf)
        self.sonars[side].publish(echo)

    def on_edge(self, corner, msg):
        """Notice when there is no floor under a corner."""
        self.no_floor[corner] = min(msg.ranges) > NO_FLOOR
        self.edges[corner].publish(Bool(data=self.no_floor[corner]))

    def on_joints(self, msg):
        """Read the bumper's switches."""
        if 'bumper_joint' in msg.name:
            self.bumped = msg.position[msg.name.index('bumper_joint')] > CLICK
            self.bumper.publish(Bool(data=self.bumped))

    def on_odom(self, msg):
        """Remember how fast the wheels turn."""
        self.speed = abs(msg.twist.twist.linear.x) + abs(msg.twist.twist.angular.z)

    def holds(self):
        """Return the reasons to hold the robot back now."""
        found = set()
        if self.pressed:
            found.add('stop button')
        if self.command_time is None or (
                self.get_clock().now() - self.command_time).nanoseconds / 1e9 > COMMAND_TIMEOUT:
            found.add('no command')
        if volts(self.charge) < EMPTY:
            found.add('battery empty')
        if self.bumped:
            found.add('bumper')
        if self.no_floor['front_left'] or self.no_floor['front_right']:
            found.add('front edge')
        if self.no_floor['rear_left'] or self.no_floor['rear_right']:
            found.add('rear edge')
        return found

    def drive(self):
        """Give the motors their speed, 50 times per second."""
        holds = self.holds()
        forward, turning = motor_command(
            self.command.linear.x, self.command.angular.z, holds)
        self.motion = (ramp(self.motion[0], forward, SPEED_UP, BRAKE),
                       ramp(self.motion[1], turning, TURN_UP, TURN_BRAKE))
        power = Twist()
        power.linear.x, power.angular.z = self.motion
        self.motors.publish(power)
        status = ', '.join(sorted(holds)) or 'ok'
        if status != self.status:
            self.status = status
            self.get_logger().info('motors: ' + status)

    def measure_battery(self):
        """Use up some of the battery, and say how much is left."""
        now = self.get_clock().now()
        if self.last_tick is not None:
            hours = (now - self.last_tick).nanoseconds / 3.6e12
            watts = ELECTRONICS + (MOTORS if self.speed > 0.02 else 0.0)
            self.charge = max(0.0, self.charge - 100 * watts * hours / CAPACITY)
        self.last_tick = now
        state = BatteryState()
        state.header.stamp = now.to_msg()
        state.voltage = volts(self.charge)
        state.percentage = self.charge / 100
        state.present = True
        state.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        state.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        self.battery.publish(state)
        self.estop.publish(Bool(data=self.pressed))
        self.board.publish(String(data=self.status or 'starting'))


def main():
    """Run the node until Ctrl+C."""
    run(VirtualEsp32)


if __name__ == '__main__':
    main()
