"""Show the robot in RViz and move its joints with sliders. No simulator."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

SHARE = get_package_share_directory('companion_robot')


def generate_launch_description():
    with open(os.path.join(SHARE, 'urdf', 'companion.urdf')) as file:
        description = file.read()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(SHARE, 'config', 'show.rviz')]),
    ])
