"""
Start the whole simulation: Gazebo hospital world + every robot in robots.yaml + RViz.

Usage: ros2 launch hospital_swarm_bringup sim.launch.py [slam:=robot_1 | nav:=robot_1]
       [headless:=true]
       [rviz:=false] [world:=hospital_floor] [robots_file:=...] [gz_verbosity:=2]
       [gpu:=auto|nvidia|off]
"""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from hospital_swarm_bringup.fleet import default_robots_file, load_fleet
from hospital_swarm_bringup.rviz_config import build_rviz_config
from launch import LaunchContext, LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

BRINGUP = get_package_share_directory('hospital_swarm_bringup')
GAZEBO = get_package_share_directory('hospital_swarm_gazebo')
TB3_GAZEBO = get_package_share_directory('turtlebot3_gazebo')
ROS_GZ_SIM = get_package_share_directory('ros_gz_sim')
NVIDIA_EGL = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'


def _truthy(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _display_on_other_gpu() -> bool:
    """Return True on hybrid laptops where a non-NVIDIA GPU drives the X display."""
    if not os.environ.get('DISPLAY') or not shutil.which('xrandr'):
        return False
    try:
        out = subprocess.run(['xrandr', '--listproviders'], capture_output=True, text=True,
                             timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    names = [line.split('name:', 1)[1].strip() for line in out.splitlines() if 'name:' in line]
    return any('NVIDIA' not in n.upper() for n in names)


def _gpu_env(mode: str) -> tuple[dict[str, str], str]:
    """
    Return the environment that renders Gazebo + RViz on the NVIDIA GPU, and a log line.

    Physics (DART) always runs on the CPU; the GPU renders the GUI, RViz and the gpu_lidar.
    """
    if mode == 'off':
        return {}, 'gpu:=off - default OpenGL/EGL vendor'
    if not (os.path.exists(NVIDIA_EGL) and shutil.which('nvidia-smi')):
        if mode == 'nvidia':
            raise RuntimeError('gpu:=nvidia but no NVIDIA driver/EGL vendor file was found')
        return {}, 'gpu:=auto - no NVIDIA driver, default renderer'
    # EGL = headless sensor rendering (--headless-rendering): skip Mesa, go straight to NVIDIA.
    env = {'__EGL_VENDOR_LIBRARY_FILENAMES': NVIDIA_EGL}
    if _display_on_other_gpu():
        # Hybrid graphics: render GLX windows (Gazebo GUI, RViz) on the NVIDIA GPU (PRIME offload).
        env.update({'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'})
        return env, 'GPU: NVIDIA via PRIME render offload (display is on another GPU)'
    return env, 'GPU: NVIDIA (it drives the display, so GLX already uses it; EGL pinned to it)'


def _require_slam_toolbox() -> None:
    """Fail before anything has started: ros2 launch leaves Gazebo running after a late error."""
    try:
        get_package_share_directory('slam_toolbox')
    except PackageNotFoundError:
        raise RuntimeError('slam:=... needs slam_toolbox. Install it with: sudo apt install '
                           'ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server') from None


def _launch(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    robots_file = arg('robots_file')
    fleet = load_fleet(robots_file)
    world = arg('world')
    world_file = world if world.endswith('.sdf') else os.path.join(GAZEBO, 'worlds',
                                                                   f'{world}.sdf')
    world_name = os.path.splitext(os.path.basename(world_file))[0]
    headless = _truthy(arg('headless'))
    mapper = arg('slam')
    if mapper:
        fleet.robot(mapper)  # fail early on a typo
        _require_slam_toolbox()
    navigator = arg('nav')
    if navigator:
        fleet.robot(navigator)
        if mapper:
            raise RuntimeError('use slam:=... to make a map or nav:=... to drive on it, not both')

    gz_args = f'-r -v {arg("gz_verbosity")} '
    if headless:
        gz_args += '-s --headless-rendering '
    gz_args += world_file

    gpu_env, gpu_msg = _gpu_env(arg('gpu').strip().lower())
    actions: list = [SetEnvironmentVariable(k, v) for k, v in gpu_env.items()]
    actions += [
        LogInfo(msg=gpu_msg),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ROS_GZ_SIM, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             output='screen',
             parameters=[{'config_file': os.path.join(BRINGUP, 'config', 'clock_bridge.yaml')}]),
    ]

    for robot in fleet.robots:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'launch',
                                                       'spawn_robot.launch.py')),
            launch_arguments={
                'namespace': robot.name, 'x': str(robot.x), 'y': str(robot.y),
                'yaw': str(robot.yaw), 'role': robot.role, 'world': world_name,
                'robots_file': robots_file, 'use_sim_time': 'true',
                'static_map_tf': 'false' if robot.name in (mapper, navigator) else 'true',
            }.items()))

    if mapper:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'launch', 'slam.launch.py')),
            launch_arguments={'robot': mapper, 'robots_file': robots_file,
                              'use_sim_time': 'true'}.items()))

    if navigator:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(BRINGUP, 'launch',
                                                       'navigation.launch.py')),
            launch_arguments={'robot': navigator, 'robots_file': robots_file}.items()))

    layout = os.path.join(os.path.dirname(world_file), f'{world_name}_layout.yaml')
    if os.path.exists(layout):
        actions.append(Node(package='hospital_swarm_bringup', executable='floor_plan_publisher',
                            output='log', parameters=[{'layout_file': layout,
                                                       'use_sim_time': True}]))

    if _truthy(arg('rviz')):
        with open(os.path.join(BRINGUP, 'rviz', 'swarm.rviz'), encoding='utf-8') as f:
            rviz_cfg = build_rviz_config(yaml.safe_load(f), fleet, slam=bool(mapper),
                                         navigator=navigator)
        rviz_file = os.path.join(tempfile.mkdtemp(prefix='hospital_swarm_rviz_'), 'swarm.rviz')
        with open(rviz_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump(rviz_cfg, f, sort_keys=False)
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', rviz_file],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='hospital_floor',
                              description='World name in hospital_swarm_gazebo/worlds, or a '
                                          'path to an .sdf file'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo server only (no GUI)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('slam', default_value='',
                              description='Robot that maps the floor with its LiDAR, e.g. '
                                          'robot_1 (empty = no SLAM)'),
        DeclareLaunchArgument('nav', default_value='',
                              description='Robot that drives itself to named places, e.g. '
                                          'robot_1 (empty = none)'),
        DeclareLaunchArgument('robots_file', default_value=default_robots_file(),
                              description='Fleet definition (robots.yaml)'),
        DeclareLaunchArgument('gz_verbosity', default_value='2',
                              description='Gazebo console verbosity 0-4'),
        DeclareLaunchArgument('gpu', default_value='auto',
                              description='auto | nvidia | off: render on the NVIDIA GPU'),
        # model:// lookups: our world props + the robot template, and turtlebot3_common meshes.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(GAZEBO, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(TB3_GAZEBO, 'models')),
        OpaqueFunction(function=_launch),
    ])
