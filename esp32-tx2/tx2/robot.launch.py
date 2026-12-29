"""
Start the programs of the real robot. robot.sh calls this file inside the container.

mapping:=true   draw a new map while someone drives with the keyboard (teach.py)
mapping:=false  drive orders on the finished map
lidar:=         the lidar's port. Empty: don't start its driver (for tests)
esp32:=         the ESP32's port
camera:=true    look for people with the TX2's camera
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

HERE = Path(__file__).parent
CONFIG = Path(os.environ['SATHI_CONFIG'])
SHARE = Path(get_package_share_directory('delivery_robot'))
ROBOT = yaml.safe_load((CONFIG / 'robot.yaml').read_text())


def settings(name, **changes):
    """Return the simulation's settings for one program, with some changes for the real robot."""
    found = yaml.safe_load((SHARE / 'config' / (name + '.yaml')).read_text())
    return {**next(iter(found.values()))['ros__parameters'], **changes}


def everything(context):
    def option(name):
        return LaunchConfiguration(name).perform(context)

    def mine(program, **more):
        return Node(package='delivery_robot', executable=program, output='screen', **more)

    actions = [
        Node(executable=str(HERE / 'link_node.py'), output='screen', parameters=[{'port': option('esp32')}]),
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--x', str(ROBOT['laser_x']), '--yaw', str(ROBOT['laser_yaw']),
                        '--frame-id', 'base_footprint', '--child-frame-id', 'laser_frame']),
        mine('safety_node'),
    ]
    if option('lidar'):
        actions.append(Node(
            package='sllidar_ros2', executable='sllidar_node', output='screen', respawn=True, respawn_delay=3.0,
            parameters=[{'channel_type': 'serial', 'serial_port': option('lidar'), 'serial_baudrate': 460800,
                         'frame_id': 'laser_frame', 'inverted': False, 'angle_compensate': True,
                         'scan_mode': 'Standard'}]))
    if option('mapping') == 'true':
        return actions + [Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                               output='log', parameters=[settings('slam')])]
    if option('camera') == 'true':      # nice: the programs that drive and stop come first
        actions.append(Node(executable=str(HERE / 'camera_node.py'), output='screen', prefix='nice -n 5',
                            exec_name='camera_node', respawn=True, respawn_delay=3.0))
    # Real wheels slip a little: AMCL must trust them less than the simulated ones
    slip = {f'alpha{i}': 0.2 for i in range(1, 5)}
    return actions + [
        Node(package='nav2_map_server', executable='map_server', output='log',
             parameters=[{'yaml_filename': str(CONFIG / 'map.yaml')}]),
        Node(package='nav2_amcl', executable='amcl', output='log', parameters=[settings('amcl', **slip)]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='log',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        mine('place_node'),
        mine('drive_node'),
        mine('delivery_node', parameters=[{'wait_minutes': float(option('wait_minutes'))}]),
        mine('web_node'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('esp32', default_value=''),
        DeclareLaunchArgument('lidar', default_value=''),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('wait_minutes', default_value='5'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(HERE / 'fastdds.xml')),
        OpaqueFunction(function=everything),
    ])
