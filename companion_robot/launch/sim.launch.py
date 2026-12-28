"""
Start the whole virtual robot: a place, two people, and the robot's programs.

place:=home     a living room (default)
place:=park     a paved path outdoors, with steps down beside it
owner:=walk     the owner walks round (default)
owner:=tour     he also shows every gesture, and has his photo taken
owner:=still    he waits. Move him with a script, see walker.py
visitor:=none   nobody else (default)
visitor:=still  a second man, in a green shirt, stands beside the route
visitor:=cross  he walks to and fro, across the route
battery:=100    percent at the start
gui:=false      no Gazebo window
rviz:=false     no RViz window

It also takes every option of robot.launch.py: mode, camera, start, web, folder.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter

SHARE = get_package_share_directory('companion_robot')

ROUTES = {
    'home': {
        'walk': '5,0 5,3 0.5,3 0.5,0',
        'tour': '4.5,0 face wait:3 right wait:4 right 5,0.3 5,3 3.5,3 '
                'face wait:2 both wait:12 0.5,3 0.5,0',
    },
    'park': {
        'walk': '12,0 12,8 0,8 0,0',
        'tour': '4,0 face wait:3 right wait:4 right 8,0 face wait:2 both wait:12 '
                '12,0 12,8 0,8 0,0',
    },
}
VISITOR = {
    'home': {'at': ('3.9', '-1.0', '2.5'), 'cross': '3.2,0.75 3.2,-1.4'},
    'park': {'at': ('5.0', '-0.9', '1.57'), 'cross': '5,1.0 5,-0.9'},
}
CLOTHES = {     # shirt, trousers: red, green and blue from 0 to 1
    'owner': ('0.80 0.24 0.20', '0.18 0.24 0.40'),
    'visitor': ('0.20 0.50 0.28', '0.35 0.33 0.30'),
}


def person(name, at, script):
    """Return the two programs that add one person and make him walk."""
    with open(os.path.join(SHARE, 'models', 'man.sdf')) as file:
        man = file.read()
    shirt, trousers = CLOTHES[name]
    man = man.replace('NAME', name).replace('SHIRT', shirt).replace('TROUSERS', trousers)
    return [
        Node(package='ros_gz_sim', executable='create',
             arguments=['-string', man, '-name', name, '-x', at[0], '-y', at[1], '-Y', at[2]]),
        Node(package='companion_robot', executable='walker', name=name + '_walker',
             parameters=[{'person': name, 'script': script}], output='screen'),
    ]


def simulation(context):
    """Return Gazebo, the people and the virtual ESP32 for the chosen options."""
    option = {name: LaunchConfiguration(name).perform(context)
              for name in ('place', 'owner', 'visitor', 'gui', 'battery')}
    place = option['place']
    window = '-r ' if option['gui'] == 'true' else '-r -s '
    actions = [
        IncludeLaunchDescription(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch', 'gz_sim.launch.py'),
            launch_arguments={
                'gz_args': window + os.path.join(SHARE, 'worlds', place + '.sdf'),
                'on_exit_shutdown': 'true',
            }.items()),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'companion', '-z', '0.005']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(SHARE, 'config', 'bridge.yaml')}]),
        Node(package='companion_robot', executable='virtual_esp32', output='screen',
             parameters=[{'battery': float(option['battery'])}]),
    ]
    actions += person('owner', ('1.5', '0', '0'), ROUTES[place].get(option['owner'], ''))
    if option['visitor'] != 'none':
        visitor = VISITOR[place]
        actions += person('visitor', visitor['at'], visitor.get(option['visitor'], ''))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('place', default_value='home', choices=['home', 'park']),
        DeclareLaunchArgument('owner', default_value='walk', choices=['walk', 'tour', 'still']),
        DeclareLaunchArgument('visitor', default_value='none',
                              choices=['none', 'still', 'cross']),
        DeclareLaunchArgument('battery', default_value='100'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera', default_value='yolo', choices=['yolo', 'pretend']),

        # Gazebo finds the robot's shapes through this path
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(SHARE)),

        # The robot's own programs, the same as on the real robot
        IncludeLaunchDescription(
            os.path.join(SHARE, 'launch', 'robot.launch.py'),
            launch_arguments={'sim_time': 'true'}.items()),

        # Everything that stands in for the real world
        GroupAction([
            SetParameter('use_sim_time', True),
            OpaqueFunction(function=simulation),
            Node(package='companion_robot', executable='pretend_camera', output='screen',
                 condition=IfCondition(PythonExpression(
                     ["'", LaunchConfiguration('camera'), "' == 'pretend'"]))),
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', os.path.join(SHARE, 'config', 'sim.rviz')],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
    ])
