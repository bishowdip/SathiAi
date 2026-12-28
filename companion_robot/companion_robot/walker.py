"""
Move one of the two simulated people. In simulation only.

He follows a script: a line of words, one for each thing that he does.
5,0      walk to x = 5 m, y = 0
face     turn to the robot
left     hold his left arm out to the side for 2 seconds
right    the same with his right arm
both     the same with both arms
wait:5   stand still for 5 seconds

Send another script at any time on /sim/owner/script (or /sim/visitor/script).
After an empty one he stands still, or you steer him on /sim/owner/cmd_vel.
"""
import math

from companion_robot.common import clamp, distance, heading, run, seconds, shortest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64, String

SPEED = 0.25        # m/s, just under the robot's top speed
TURN = 0.8          # rad/s
ARRIVED = 0.15      # metres
STRIDE = 0.9        # metres walked in one full swing of the legs
OUT = 1.5           # radians: how far an arm goes up. 1.57 is level
HOLD = 2.0          # seconds that an arm stays out
ARMS = {'left': (OUT, 0.0), 'right': (0.0, OUT), 'both': (OUT, OUT)}


def walk_command(x, y, yaw, target, speed=SPEED):
    """Return (forward, turning) speeds that lead to the target."""
    error = shortest(math.atan2(target[1] - y, target[0] - x) - yaw)
    turning = clamp(2.0 * error, -TURN, TURN)
    return (speed if abs(error) < 0.5 else 0.0), turning


def swing(walked, speed):
    """Return the angle of the left leg, in radians. It stops when he does."""
    return min(0.4, 1.6 * abs(speed)) * math.sin(2 * math.pi * walked / STRIDE)


def act(word, seconds_in, x, y, yaw, robot, speed=SPEED):
    """
    Return what one word of the script means at this moment.

    That is (forward speed, turning speed, (left arm, right arm), finished).
    robot is the robot's (x, y), and seconds_in is how long he has been busy
    with this word.
    """
    arms = ARMS.get(word, (0.0, 0.0))
    if word in ARMS:
        return 0.0, 0.0, arms, seconds_in > HOLD
    if word == 'face':
        error = shortest(math.atan2(robot[1] - y, robot[0] - x) - yaw)
        return 0.0, clamp(2.0 * error, -TURN, TURN), arms, abs(error) < 0.05
    if word.startswith('wait:'):
        return 0.0, 0.0, arms, seconds_in > float(word[5:])
    target = tuple(float(number) for number in word.split(','))
    if distance((x, y), target) < ARRIVED:
        return 0.0, 0.0, arms, True
    return walk_command(x, y, yaw, target, speed) + (arms, False)


class Walker(Node):
    """Lead one person through his script."""

    def __init__(self):
        super().__init__('walker')
        name = '/sim/' + self.declare_parameter('person', 'owner').value
        self.declare_parameter('speed', SPEED)
        self.repeat = self.declare_parameter('repeat', True).value
        self.robot = (0.0, 0.0)
        self.last = None            # (x, y, time)
        self.walked = 0.0
        self.walking = 0.0          # his real speed, smoothed
        self.start(self.declare_parameter('script', '').value)

        self.velocity = self.create_publisher(Twist, name + '/cmd_vel', 10)
        self.joints = [self.create_publisher(Float64, f'{name}/{joint}', 10)
                       for joint in ('stride', 'stride_back', 'left_arm_out', 'right_arm_out')]
        self.create_subscription(Odometry, '/sim/robot', self.on_robot, 10)
        self.create_subscription(Odometry, name, self.on_person, 10)
        self.create_subscription(String, name + '/script', self.on_script, 10)

    def start(self, script):
        """Begin a script."""
        self.words = script.split()
        self.step = 0
        self.step_time = None

    def on_script(self, msg):
        """Drop the old script, and stand still if the new one is empty."""
        self.start(msg.data)
        self.velocity.publish(Twist())

    def on_robot(self, msg):
        """Remember where the robot is, to turn to it."""
        self.robot = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_person(self, msg):
        """Do the next bit each time his position arrives."""
        now = seconds(msg.header.stamp)
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        arms = (0.0, 0.0)
        if self.step < len(self.words):
            if self.step_time is None:
                self.step_time = now
            command = Twist()
            command.linear.x, command.angular.z, arms, finished = act(
                self.words[self.step], now - self.step_time, x, y,
                heading(msg.pose.pose.orientation), self.robot,
                self.get_parameter('speed').value)
            self.velocity.publish(command)
            if finished:
                self.step += 1
                self.step_time = None
                if self.repeat and self.step == len(self.words):
                    self.step = 0
        leg = self.leg_angle(x, y, now)
        for publisher, angle in zip(self.joints, (leg, -leg) + arms):
            publisher.publish(Float64(data=angle))

    def leg_angle(self, x, y, now):
        """Swing the legs to match how far he has walked."""
        if self.last is not None and now > self.last[2]:
            step = distance((x, y), self.last)
            self.walked += step
            self.walking += 0.2 * (step / (now - self.last[2]) - self.walking)
        self.last = (x, y, now)
        return swing(self.walked, self.walking)


def main():
    """Run the node until Ctrl+C."""
    run(Walker)


if __name__ == '__main__':
    main()
