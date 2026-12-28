"""
Spawn ONE robot into a running hospital world.

Starts, all in namespace /<namespace>:
  - ros_gz_sim create      (SDF generated from the template with this robot's topics/frames/colour)
  - ros_gz_bridge          (cmd_vel, odom, scan, imu, joint_states, and <ns>/tf -> /tf)
  - robot_state_publisher  (frame_prefix "<namespace>/")
  - static map -> <namespace>/odom at the spawn pose (not with static_map_tf:=false: for the
    robot that is mapping, slam.launch.py provides it)
  - role_publisher         (latched <ns>/role)

To add a fourth robot by hand:

  ros2 launch hospital_swarm_bringup spawn_robot.launch.py namespace:=robot_4 x:=6.5 y:=-8.6 \
      yaw:=1.57 role:=slave

"""

from __future__ import annotations

import os
import tempfile

from hospital_swarm_bringup.fleet import default_robots_file, load_fleet, RobotSpec
from hospital_swarm_bringup.robot_model import (base_urdf_path, bridge_entries, render_sdf,
                                                render_urdf, sdf_template_path)
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _spawn(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    fleet = load_fleet(arg('robots_file'))
    robot = RobotSpec(name=arg('namespace'), x=float(arg('x')), y=float(arg('y')),
                      yaw=float(arg('yaw')), role=arg('role'))
    use_sim_time = arg('use_sim_time').lower() == 'true'

    out_dir = tempfile.mkdtemp(prefix=f'hospital_swarm_{robot.name}_')
    with open(sdf_template_path(), encoding='utf-8') as f:
        sdf = render_sdf(f.read(), robot, fleet)
    sdf_file = os.path.join(out_dir, 'model.sdf')
    with open(sdf_file, 'w', encoding='utf-8') as f:
        f.write(sdf)
    bridge_file = os.path.join(out_dir, 'bridge.yaml')
    with open(bridge_file, 'w', encoding='utf-8') as f:
        yaml.safe_dump(bridge_entries(robot, fleet), f, sort_keys=False)
    with open(base_urdf_path(), encoding='utf-8') as f:
        urdf = render_urdf(f.read(), robot, fleet)

    actions = [
        Node(package='ros_gz_sim', executable='create', name='spawner', namespace=robot.name,
             output='screen',
             arguments=['-world', arg('world'), '-file', sdf_file, '-name', robot.name,
                        '-x', str(robot.x), '-y', str(robot.y), '-z', '0.02',
                        '-Y', str(robot.yaw)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             namespace=robot.name, output='screen',
             parameters=[{'config_file': bridge_file, 'use_sim_time': use_sim_time}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=robot.name, output='screen',
             parameters=[{'robot_description': urdf, 'frame_prefix': f'{robot.name}/',
                          'use_sim_time': use_sim_time}]),
        Node(package='hospital_swarm_bringup', executable='role_publisher',
             namespace=robot.name, output='screen',
             parameters=[{'role': robot.role, 'use_sim_time': use_sim_time}]),
    ]
    if arg('static_map_tf').lower() == 'true':
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
            namespace=robot.name, output='log',
            arguments=['--x', str(robot.x), '--y', str(robot.y), '--z', '0',
                       '--yaw', str(robot.yaw), '--pitch', '0', '--roll', '0',
                       '--frame-id', 'map', '--child-frame-id', f'{robot.name}/odom'],
            parameters=[{'use_sim_time': use_sim_time}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', description='Robot name = namespace = gz model name'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x in map [m]'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y in map [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw [rad]'),
        DeclareLaunchArgument('role', default_value='slave', description='master | slave'),
        DeclareLaunchArgument('static_map_tf', default_value='true',
                              description='Publish static map -> <namespace>/odom; false if '
                                          'SLAM localises this robot'),
        DeclareLaunchArgument('world', default_value='hospital_floor',
                              description='Name of the running gz world'),
        DeclareLaunchArgument('robots_file', default_value=default_robots_file(),
                              description='robots.yaml (for role colours and cmd_vel type)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_spawn),
    ])
