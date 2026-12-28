"""
Start the whole virtual delivery robot.

window:=false   no Gazebo window
people:=false   nobody on the street, no car, no crate
mapping:=true   draw the map instead of driving orders (then run: ros2 run delivery_robot survey)
film:=true      add a flying camera for videos (topic /film/follow in Gazebo)
wait_minutes:=5 how long the robot waits at a door for the customer
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
import xacro

SHARE = Path(get_package_share_directory('delivery_robot'))
MINE = 'delivery_robot'


def spawn(name, sdf, x, y, yaw=0.0, z=0.0):
    return Node(package='ros_gz_sim', executable='create', name='create_' + name, output='log',
                arguments=['-world', 'street', '-string', sdf, '-name', name,
                           '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)])


def man(name, shirt, trousers):
    text = (SHARE / 'models/man.sdf').read_text()
    return text.replace('NAME', name).replace('SHIRT', shirt).replace('TROUSERS', trousers)


def brick(name, size, colour, mass=None):
    """A box. Without a mass it can't be moved."""
    shape = f'<geometry><box><size>{size}</size></box></geometry>'
    a, b, c = map(float, size.split())
    body = '<static>true</static>' if mass is None else ''
    weight = '' if mass is None else (
        f'<inertial><mass>{mass}</mass><inertia><ixx>{mass*(b*b+c*c)/12}</ixx><iyy>{mass*(a*a+c*c)/12}</iyy>'
        f'<izz>{mass*(a*a+b*b)/12}</izz></inertia></inertial>')
    return (f'<sdf version="1.9"><model name="{name}">{body}<link name="link">{weight}<collision name="c">{shape}</collision>'
            f'<visual name="v">{shape}<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material></visual>'
            '</link></model></sdf>')


def everything(context):
    def option(name):
        return LaunchConfiguration(name).perform(context)
    mapping, people = option('mapping') == 'true', option('people') == 'true'
    robot = xacro.process_file(str(SHARE / 'urdf/robot.urdf.xacro'),
                               mappings={'sizes': str(SHARE / 'config/robot.yaml'), 'film': option('film')}).toxml()
    window = '-r ' if option('window') == 'true' else '-r -s '
    actions = [
        IncludeLaunchDescription(
            get_package_share_directory('ros_gz_sim') + '/launch/gz_sim.launch.py',
            launch_arguments={'gz_args': window + str(SHARE / 'worlds/street.sdf'), 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log',
             parameters=[{'config_file': str(SHARE / 'config/bridge.yaml')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': robot}]),
        Node(package='ros_gz_sim', executable='create', output='log',
             arguments=['-world', 'street', '-topic', 'robot_description', '-name', 'delivery', '-z', '0.003']),
        Node(package=MINE, executable='virtual_esp32', output='screen'),
        Node(package=MINE, executable='safety_node', output='screen'),
    ]
    if mapping:
        actions.append(IncludeLaunchDescription(
            get_package_share_directory('slam_toolbox') + '/launch/online_async_launch.py',
            launch_arguments={'slam_params_file': str(SHARE / 'config/slam.yaml'), 'use_sim_time': 'true'}.items()))
        return actions
    actions += [
        Node(package='nav2_map_server', executable='map_server', output='log',
             parameters=[{'yaml_filename': str(SHARE / 'maps/street.yaml')}]),
        Node(package='nav2_amcl', executable='amcl', output='log', parameters=[str(SHARE / 'config/amcl.yaml')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='log',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        Node(package=MINE, executable='place_node', output='screen'),
        Node(package=MINE, executable='people_node', output='screen'),
        Node(package=MINE, executable='drive_node', output='screen'),
        Node(package=MINE, executable='delivery_node', output='screen',
             parameters=[{'wait_minutes': float(option('wait_minutes'))}]),
        Node(package=MINE, executable='web_node', output='screen'),
        Node(package=MINE, executable='street_life', output='screen', parameters=[{'lively': people}]),
        spawn('parcel', brick('parcel', '0.10 0.08 0.06', '0.72 0.50 0.28', 0.3), -0.55, 0.6, z=0.03),
        spawn('customer', man('customer', '0.20 0.50 0.28', '0.35 0.33 0.30'), -4, 8),
        spawn('walker', man('walker', '0.80 0.24 0.20', '0.18 0.24 0.40'), 3.1, 1.0 if people else 9.0, -1.5708),
        spawn('car', (SHARE / 'models/car.sdf').read_text(), 6.0, -2.15 if people else 9.0, 1.5708),
        spawn('crate', brick('crate', '0.35 0.35 0.40', '0.62 0.44 0.22'), 1.7, -0.05 if people else 9.0, z=0.2),
        spawn('barrier', brick('barrier', '0.12 2.4 0.5', '0.95 0.75 0.05'), 3.0, 10.0, z=0.25),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('window', default_value='true'),
        DeclareLaunchArgument('people', default_value='true'),
        DeclareLaunchArgument('film', default_value='false'),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('wait_minutes', default_value='5'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(SHARE / 'config/fastdds.xml')),
        SetParameter('use_sim_time', True),
        OpaqueFunction(function=everything),
    ])
