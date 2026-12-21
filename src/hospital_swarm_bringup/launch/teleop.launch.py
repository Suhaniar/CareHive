"""
Drive the swarm: one Xbox controller for every robot, plus an optional keyboard teleop.

Xbox controller:  ros2 launch hospital_swarm_bringup teleop.launch.py
Keyboard too:     ros2 launch hospital_swarm_bringup teleop.launch.py robot:=robot_2 keyboard:=true
Keyboard only:    ros2 launch hospital_swarm_bringup teleop.launch.py joy:=false keyboard:=true
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from hospital_swarm_bringup.fleet import default_robots_file, load_fleet
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

BRINGUP = get_package_share_directory('hospital_swarm_bringup')


def _truthy(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _keyboard_speeds(xbox_file: str) -> tuple[float, float]:
    """Keyboard start speeds = the joystick's normal mode (TB3 limits, not the 0.5 m/s default)."""
    with open(xbox_file, encoding='utf-8') as f:
        params = (yaml.safe_load(f) or {}).get('swarm_teleop_node', {}).get('ros__parameters', {})
    return float(params.get('normal_linear', 0.13)), float(params.get('normal_angular', 0.9))


def _launch(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    fleet = load_fleet(arg('robots_file'))
    xbox = arg('xbox_config')
    actions: list = []

    if _truthy(arg('joy')):
        actions += [
            Node(package='joy', executable='joy_node', name='joy_node', output='screen',
                 parameters=[xbox, {'device_id': int(arg('joy_device_id')),
                                    'use_sim_time': True}]),
            Node(package='swarm_teleop', executable='swarm_teleop_node',
                 name='swarm_teleop_node', output='screen',
                 parameters=[xbox, {'robots': fleet.names,
                                    'cmd_vel_stamped': fleet.cmd_vel_stamped,
                                    'use_sim_time': True}]),
        ]

    if _truthy(arg('keyboard')):
        robot = arg('robot') or fleet.names[0]
        fleet.robot(robot)  # fail early on a typo
        speed, turn = _keyboard_speeds(xbox)
        params: dict = {'stamped': fleet.cmd_vel_stamped, 'speed': speed, 'turn': turn,
                        'use_sim_time': True}
        if fleet.cmd_vel_stamped:
            params['frame_id'] = f'{robot}/base_footprint'
        actions.append(Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard',
                            name=f'keyboard_teleop_{robot}', output='screen',
                            prefix='xterm -title "keyboard teleop: ' + robot + '" -e',
                            remappings=[('cmd_vel', f'/{robot}/cmd_vel')],
                            parameters=[params]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robots_file', default_value=default_robots_file()),
        DeclareLaunchArgument('xbox_config',
                              default_value=os.path.join(BRINGUP, 'config', 'xbox.yaml'),
                              description='Joystick mapping, speeds and joy_node settings'),
        DeclareLaunchArgument('joy', default_value='true',
                              description='Start joy_node + swarm_teleop_node'),
        DeclareLaunchArgument('joy_device_id', default_value='0',
                              description='SDL joystick index (0 = first controller)'),
        DeclareLaunchArgument('keyboard', default_value='false',
                              description='Also start teleop_twist_keyboard in an xterm'),
        DeclareLaunchArgument('robot', default_value='',
                              description='Robot the keyboard drives (default: first robot)'),
        OpaqueFunction(function=_launch),
    ])
