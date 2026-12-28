"""
Build a map of the floor from one robot's LiDAR with slam_toolbox (online, asynchronous).

Normally started by the simulation:

  ros2 launch hospital_swarm_bringup sim.launch.py slam:=robot_1

which also leaves the map -> robot_1/odom transform to SLAM. To start this file on its own, spawn
the robot with static_map_tf:=false.

Two nodes: imu_odometry gives slam_toolbox an odometry with the IMU's heading (see there why), and
slam_toolbox corrects what drift is left with the LiDAR.

Publishes /map and /map_metadata (latched) and /<robot>/pose. Save the map with nav2_map_server's
map_saver_cli: slam_toolbox's own save_map service looks for the map in the robot's namespace and
fails.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from hospital_swarm_bringup.fleet import default_robots_file, load_fleet
from hospital_swarm_bringup.slam import slam_frames, slam_odom_frame
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, OpaqueFunction,
                            RegisterEventHandler)
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

BRINGUP = get_package_share_directory('hospital_swarm_bringup')


def _launch(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    fleet = load_fleet(arg('robots_file'))
    spec = fleet.robot(arg('robot') or fleet.names[0])  # fails early on a typo
    robot = spec.name
    use_sim_time = arg('use_sim_time').lower() == 'true'

    odometry = Node(package='hospital_swarm_bringup', executable='imu_odometry', namespace=robot,
                    output='screen',
                    parameters=[{'x': spec.x, 'y': spec.y, 'yaw': spec.yaw,
                                 'parent_frame': slam_odom_frame(robot),
                                 'use_sim_time': use_sim_time}])
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace=robot, output='screen',
                         parameters=[arg('slam_config'),
                                     {**slam_frames(robot), 'use_sim_time': use_sim_time}])

    def change_state(transition: int) -> EmitEvent:
        return EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                           transition_id=transition))

    # A lifecycle node does nothing until it is configured and then activated.
    return [
        odometry,
        slam,
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
            entities=[change_state(Transition.TRANSITION_ACTIVATE)])),
        change_state(Transition.TRANSITION_CONFIGURE),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='',
                              description='Robot that maps the floor (default: first robot)'),
        DeclareLaunchArgument('robots_file', default_value=default_robots_file()),
        DeclareLaunchArgument('slam_config',
                              default_value=os.path.join(BRINGUP, 'config', 'slam.yaml'),
                              description='slam_toolbox tuning'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_launch),
    ])
