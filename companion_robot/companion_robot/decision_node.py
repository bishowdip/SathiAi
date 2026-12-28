"""
Decide what the robot does, and publish it on /robot/state.

IDLE            stand still, and wait for a command
FOLLOWING       follow the owner
OWNER_LOST      camera and LiDAR have lost the owner for 1 second: stop and wait
SEARCHING       turn round once, to look for the owner
PHOTO_MODE      stand still while the photo node takes a photo
EMERGENCY_STOP  the safety node stopped the robot: a person must reset it

Commands come on /robot/command: follow, stay or photo. While it follows, it
beeps when the owner gets too far ahead: "wait for me".
"""
import math

from companion_robot.common import run
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String, UInt8

LOST_AFTER = 1.0        # seconds without seeing the owner
SEEN = 0.5              # seconds: seen this recently means they are back
WAIT = 2.0              # seconds to wait before it starts to search
SEARCH = 14.0           # seconds: long enough for one full turn
PHOTO_TIME = 40.0       # seconds: give up on the photo after this
LOW_BATTERY = 10.8      # volts: 3.6 V in each of the three cells
BATTERY_BEEP = 30.0     # seconds between two battery warnings
TOO_FAR = 3.0           # metres: it asks the owner to wait
WAIT_BEEP = 4.0         # seconds between two of these

COMMANDS = ('follow', 'stay', 'photo')
BEEPS = {               # how many times it beeps when it gets into a state
    'FOLLOWING': 1,
    'OWNER_LOST': 2,
    'EMERGENCY_STOP': 4,
}


def next_state(state, time, unseen, command=None, stopped=False,
               low_battery=False, photo_done=False, before_photo='FOLLOWING'):
    """
    Return the robot's state for this moment.

    time is how long it has been in its state, and unseen how long ago it
    saw the owner, both in seconds. unseen is infinite if it never did.
    """
    if stopped:
        return 'EMERGENCY_STOP'
    if state == 'EMERGENCY_STOP' or low_battery or command == 'stay':
        return 'IDLE'
    if state in ('OWNER_LOST', 'SEARCHING') and unseen < SEEN:
        return 'FOLLOWING'
    if state in ('IDLE', 'FOLLOWING') and command == 'photo' and unseen < LOST_AFTER:
        return 'PHOTO_MODE'
    if state == 'IDLE' and command == 'follow' and unseen < math.inf:
        return 'FOLLOWING'
    if state == 'FOLLOWING' and unseen > LOST_AFTER:
        return 'OWNER_LOST'
    if state == 'OWNER_LOST' and time > WAIT:
        return 'SEARCHING'
    if state == 'SEARCHING' and time > SEARCH:
        return 'IDLE'
    if state == 'PHOTO_MODE':
        if command == 'follow':
            return 'FOLLOWING'
        if photo_done or time > PHOTO_TIME:
            return before_photo
    return state


class DecisionNode(Node):
    """Watch everything, and say what the robot does now."""

    def __init__(self):
        super().__init__('decision_node')
        self.start = self.declare_parameter('start', True).value
        self.state = 'IDLE'
        self.since = None           # when it got into this state
        self.seen = None            # when it last knew where the owner is
        self.away = 0.0             # metres to the owner
        self.last_wait = None
        self.command = None
        self.stopped = False
        self.low_battery = False
        self.last_warning = None
        self.photo_done = False
        self.before_photo = 'FOLLOWING'

        for topic in ('/owner/pose', '/owner/legs'):
            self.create_subscription(PoseStamped, topic, self.on_owner, 10)
        self.create_subscription(String, '/robot/command', self.on_command, 10)
        self.create_subscription(Bool, '/safety/stopped', self.on_stopped, 10)
        self.create_subscription(BatteryState, '/battery', self.on_battery, 10)
        self.create_subscription(String, '/photo/saved', self.on_photo, 10)
        self.publisher = self.create_publisher(String, '/robot/state', 10)
        self.beeper = self.create_publisher(UInt8, '/beep', 10)
        self.create_timer(0.1, self.update)

    def on_owner(self, msg):
        """Notice that it knows where the owner is. The first time, start to follow."""
        if self.seen is None and self.start:
            self.command = 'follow'
        self.seen = self.get_clock().now()
        self.away = math.hypot(msg.pose.position.x, msg.pose.position.y)

    def on_command(self, msg):
        """Remember a command until the next update."""
        if msg.data in COMMANDS:
            self.command = msg.data
        else:
            self.get_logger().warn(f'unknown command: {msg.data}')

    def on_stopped(self, msg):
        """Remember whether the safety node has stopped the robot."""
        self.stopped = msg.data

    def on_battery(self, msg):
        """Notice a low battery. Only a fresh battery makes it go again."""
        self.low_battery = self.low_battery or 0.0 < msg.voltage < LOW_BATTERY

    def on_photo(self, msg):
        """Notice that the photo is taken."""
        self.photo_done = True

    def ago(self, stamp):
        """Return how many seconds ago something was."""
        if stamp is None:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    def update(self):
        """Work out the state and publish it, 10 times per second."""
        state = next_state(
            self.state, self.ago(self.since), self.ago(self.seen), self.command,
            self.stopped, self.low_battery, self.photo_done, self.before_photo)
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
            if state == 'PHOTO_MODE':
                self.before_photo = self.state
            beeps = 3 if (self.state, state) == ('SEARCHING', 'IDLE') else BEEPS.get(state, 0)
            if beeps:
                self.beeper.publish(UInt8(data=beeps))
            self.state = state
            self.since = self.get_clock().now()
        self.command = None
        self.photo_done = False
        self.publisher.publish(String(data=self.state))

        if (self.state == 'FOLLOWING' and self.away > TOO_FAR
                and self.ago(self.last_wait) > WAIT_BEEP):
            self.last_wait = self.get_clock().now()
            self.get_logger().info('wait for me')
            self.beeper.publish(UInt8(data=2))
        if self.low_battery and self.ago(self.last_warning) > BATTERY_BEEP:
            self.last_warning = self.get_clock().now()
            self.get_logger().warn('the battery is nearly empty')
            self.beeper.publish(UInt8(data=5))


def main():
    """Run the node until Ctrl+C."""
    run(DecisionNode)


if __name__ == '__main__':
    main()
