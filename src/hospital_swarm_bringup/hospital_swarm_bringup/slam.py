"""
Frame and topic names for the robot that maps the floor with slam_toolbox.

config/slam.yaml holds the tuning. The names here follow from the robot's name, so any robot in
robots.yaml can be the mapper. TF while a robot is mapping (the others keep map -> <name>/odom):

  map -> <robot>/odom_imu        slam_toolbox: the drift correction, identity at the start
      -> <robot>/odom            imu_odometry: the spawn pose + heading correction from the IMU
      -> <robot>/base_footprint  wheel odometry (Gazebo)

Why the extra frame: slam_toolbox starts every new map at the origin of its odom frame. With
<robot>/odom that is the charging dock, and the map would come out shifted and turned by 90 deg.
odom_imu coincides with `map` at the start, so the map is in hospital coordinates, the same as the
Gazebo world, the floor plan and the other robots.
"""

from __future__ import annotations


def slam_odom_frame(robot: str) -> str:
    return f'{robot}/odom_imu'


def slam_frames(robot: str) -> dict[str, str]:
    """slam_toolbox parameters that depend on which robot is mapping."""
    return {
        'map_frame': 'map',
        'odom_frame': slam_odom_frame(robot),
        'base_frame': f'{robot}/base_footprint',
        'scan_topic': f'/{robot}/scan',
        'map_name': '/map',
    }
