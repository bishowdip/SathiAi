"""
Start the robot's own programs. The simulation starts the same ones.

mode:=follow     the robot decides for itself what to do (default)
mode:=drive      you drive it, on /cmd_vel_raw
camera:=yolo     it finds its owner in the camera picture (default)
camera:=pretend  another program publishes /owner/pose
start:=true      it follows as soon as it knows its owner (default)
web:=true        the monitoring page, on port 6081 (default)
folder:=~/sathi_data   where it keeps photos and journeys
sim_time:=false  true only in the simulation
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter

SHARE = get_package_share_directory('companion_robot')


def is_set(name, value):
    """Return a condition: this launch option has this value."""
    return IfCondition(PythonExpression(["'", LaunchConfiguration(name), "' == '", value, "'"]))


def ours(executable, **options):
    """Return one of this package's own programs."""
    return Node(package='companion_robot', executable=executable, output='screen', **options)


def generate_launch_description():
    with open(os.path.join(SHARE, 'urdf', 'companion.urdf')) as file:
        description = file.read()
    folder = {'folder': LaunchConfiguration('folder')}

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='follow', choices=['follow', 'drive']),
        DeclareLaunchArgument('camera', default_value='yolo', choices=['yolo', 'pretend']),
        DeclareLaunchArgument('start', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('web', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('folder', default_value='~/sathi_data'),
        DeclareLaunchArgument('sim_time', default_value='false', choices=['true', 'false']),

        # How the programs send their messages. The file says why
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               os.path.join(SHARE, 'config', 'fastdds.xml')),

        GroupAction([
            SetParameter('use_sim_time', PythonExpression(
                ["'", LaunchConfiguration('sim_time'), "' == 'true'"])),

            # Where every part of the robot is
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': description}]),

            # Always on, also when you drive
            ours('safety_node'),
            ours('journey_log', parameters=[folder]),
            ours('web_page', parameters=[folder], condition=is_set('web', 'true')),

            # The owner: see them, hold on to them, and guess where they go
            ours('find_owner', condition=is_set('camera', 'yolo')),
            ours('find_legs'),
            ours('predict_owner'),

            # What to do
            GroupAction(condition=is_set('mode', 'follow'), actions=[
                ours('gestures', condition=is_set('camera', 'yolo')),
                ours('decision_node', parameters=[{'start': LaunchConfiguration('start')}]),
                ours('photo_node', parameters=[folder]),
                # The prediction already bridges 0.8 s, so 0.2 s is left of the 1 s rule
                ours('follow_node', parameters=[{'lost_timeout': 0.2}],
                     remappings=[('/owner/pose', '/owner/predicted_pose')]),
            ]),
        ]),
    ])
