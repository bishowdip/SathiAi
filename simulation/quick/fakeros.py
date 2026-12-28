"""Just enough of ROS 2 to run our programs without ROS, on a clock of our own. Only for the quick street."""
import sys
import types


class Thing:
    """An object with any fields."""

    def __init__(self, **fields):
        self.__dict__.update(fields)


def message(kind, /, **fields):
    """Make a message type. Each field has a function that returns its first value."""
    def start(self, **given):
        for name, first in fields.items():
            setattr(self, name, given.pop(name) if name in given else first())
        assert not given, (kind, given)
    return type(kind, (), {'__init__': start})


def header():
    return Thing(stamp=Thing(sec=0, nanosec=0), frame_id='')


Vector = message('Vector3', x=float, y=float, z=float)
Turn = message('Quaternion', x=float, y=float, z=float, w=lambda: 1.0)
Twist = message('Twist', linear=Vector, angular=Vector)
Pose = message('Pose', position=Vector, orientation=Turn)
PoseStamped = message('PoseStamped', header=header, pose=Pose)
PoseArray = message('PoseArray', header=header, poses=list)
Path = message('Path', header=header, poses=list)
Odometry = message('Odometry', header=header, pose=lambda: Thing(pose=Pose()), twist=lambda: Thing(twist=Twist()))
OccupancyGrid = message('OccupancyGrid', header=header, data=list,
                        info=lambda: Thing(resolution=0.05, width=0, height=0, origin=Pose()))
LaserScan = message('LaserScan', header=header, angle_min=float, angle_max=float, angle_increment=float,
                    range_min=float, range_max=float, ranges=list)
Range = message('Range', header=header, radiation_type=int, field_of_view=float, min_range=float, max_range=float,
                range=float)
Range.ULTRASOUND = 0
Imu = message('Imu', header=header, linear_acceleration=Vector, orientation_covariance=lambda: [0.0] * 9)
JointState = message('JointState', header=header, name=list, position=list, velocity=list)
Image = message('Image', header=header, height=int, width=int, encoding=str, data=bytes)
String, Bool, Float32, Float64 = (message(name, data=first) for name, first in (
    ('String', str), ('Bool', bool), ('Float32', float), ('Float64', float)))
Trigger = Thing(Request=message('Request'), Response=message('Response', success=bool, message=str))
Entity = message('Entity', name=str, type=int)
Entity.MODEL = 2
SetEntityPose = Thing(Request=message('Request', entity=Entity, pose=Pose))


class World:
    """The clock, the topics, the services and the timers."""

    def __init__(self):
        self.t, self.listeners, self.services, self.timers = 100.0, {}, {}, []

    def listen(self, topic, call):
        self.listeners.setdefault(topic, []).append(call)

    def publish(self, topic, msg):
        for call in self.listeners.get(topic, ()):
            call(msg)

    def run_timers(self):
        for timer in self.timers:
            while self.t >= timer[1] - 1e-9:
                timer[1] += timer[0]
                timer[2]()


world = World()


class Node:
    """Takes the place of rclpy's Node."""

    def __init__(self, name):
        self.name = name

    def create_publisher(self, _, topic, *__):
        return Thing(publish=lambda msg: world.publish(topic, msg))

    def create_subscription(self, _, topic, call, *__):
        world.listen(topic, call)

    def create_timer(self, period, call):
        world.timers.append([period, world.t + period * (0.3 + 0.1 * len(world.timers) % 0.6), call])

    def create_service(self, kind, name, call):
        world.services[name] = (kind, call)

    def create_client(self, _, name):
        def ask(request):
            if name in world.services:
                kind, call = world.services[name]
                call(request, kind.Response())
            else:
                world.publish('service ' + name, request)
        return Thing(call_async=ask)

    def declare_parameter(self, _, first, *__):
        return Thing(value=first)

    def get_clock(self):
        return Thing(now=lambda: Thing(nanoseconds=world.t * 1e9, to_msg=lambda: header().stamp))

    def get_logger(self):
        return Thing(info=str, warn=str, warning=str, error=str)       # nobody reads it


def install(share):
    """Let `import rclpy` and the like find the things above. share is the folder of the package."""
    def module(name, **things):
        sys.modules[name] = types.ModuleType(name)
        sys.modules[name].__dict__.update(things)
    unused = type('Unused', (), {'__init__': lambda self, *_, **__: None, 'TRANSIENT_LOCAL': 1, 'BEST_EFFORT': 2})
    module('rclpy')
    module('rclpy.node', Node=Node)
    module('rclpy.executors', ExternalShutdownException=type('Ended', (Exception,), {}))
    module('rclpy.time', Time=unused)
    module('rclpy.qos', DurabilityPolicy=unused, QoSProfile=unused, ReliabilityPolicy=unused, qos_profile_sensor_data=None)
    for name, kinds in (('geometry_msgs', (Twist, Pose, PoseStamped, PoseArray)),
                        ('nav_msgs', (Odometry, OccupancyGrid, Path)),
                        ('sensor_msgs', (LaserScan, Range, Imu, JointState, Image)),
                        ('std_msgs', (String, Bool, Float32, Float64)),
                        ('ros_gz_interfaces', (Entity,))):
        module(name)
        module(name + '.msg', **{kind.__name__: kind for kind in kinds})
    module('std_srvs')
    module('std_srvs.srv', Trigger=Trigger)
    module('ros_gz_interfaces.srv', SetEntityPose=SetEntityPose)
    module('ament_index_python')
    module('ament_index_python.packages', get_package_share_directory=lambda _: str(share))
    module('tf2_ros', Buffer=unused, TransformListener=unused, TransformException=type('NoPlace', (Exception,), {}))
