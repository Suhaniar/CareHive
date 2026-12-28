"""
Let one robot drive itself: Nav2 localisation and route planning + our LQR navigator.

Normally started by the simulation:

  ros2 launch hospital_swarm_bringup sim.launch.py nav:=robot_1
  ros2 run hospital_swarm_navigation goto robot_1 ISOLATION 1

which also leaves the map -> robot_1/odom transform to this file. TF for that robot is the same as
while mapping (see slam.py), with amcl in the place of slam_toolbox.
"""

from __future__ import annotations

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from hospital_swarm_bringup.fleet import default_robots_file, load_fleet
from hospital_swarm_bringup.navigation import render_nav2_params
from hospital_swarm_bringup.slam import slam_odom_frame
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRINGUP = get_package_share_directory('hospital_swarm_bringup')


def _launch(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    config = os.path.join(get_package_share_directory('hospital_swarm_navigation'), 'config')
    fleet = load_fleet(arg('robots_file'))
    spec = fleet.robot(arg('robot') or fleet.names[0])  # fails early on a typo
    robot = spec.name

    with open(os.path.join(config, 'nav2.yaml'), encoding='utf-8') as f:
        params = render_nav2_params(f.read(), spec, os.path.abspath(arg('map')))
    params_file = os.path.join(tempfile.mkdtemp(prefix=f'hospital_swarm_{robot}_nav_'),
                               'nav2.yaml')
    with open(params_file, 'w', encoding='utf-8') as f:
        f.write(params)

    def nav2(package: str, executable: str, name: str) -> Node:
        return Node(package=package, executable=executable, name=name, namespace=robot,
                    output='screen', parameters=[params_file])

    return [
        Node(package='hospital_swarm_bringup', executable='imu_odometry', namespace=robot,
             output='screen',
             parameters=[{'x': spec.x, 'y': spec.y, 'yaw': spec.yaw,
                          'parent_frame': slam_odom_frame(robot), 'use_sim_time': True}]),
        nav2('nav2_map_server', 'map_server', 'map_server'),
        nav2('nav2_amcl', 'amcl', 'amcl'),
        nav2('nav2_planner', 'planner_server', 'planner_server'),
        nav2('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager'),
        Node(package='hospital_swarm_navigation', executable='navigator', namespace=robot,
             output='screen',
             parameters=[os.path.join(config, 'navigator.yaml'),
                         {'cmd_vel_stamped': fleet.cmd_vel_stamped, 'use_sim_time': True}]),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='',
                              description='Robot that drives itself (default: first robot)'),
        DeclareLaunchArgument('robots_file', default_value=default_robots_file()),
        DeclareLaunchArgument('map',
                              default_value=os.path.join(BRINGUP, 'maps', 'hospital_floor.yaml'),
                              description='Map to localise and plan on'),
        OpaqueFunction(function=_launch),
    ])
