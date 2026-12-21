"""
Per-robot files generated at launch time.

Gazebo SDF, URDF for robot_state_publisher and the ros_gz_bridge config: pure string
functions, plus thin wrappers that find their inputs.
"""

from __future__ import annotations

import os
import re

from hospital_swarm_bringup.fleet import Fleet, RGBA, RobotSpec


def _rgba(c: RGBA, scale: float = 1.0) -> str:
    return ' '.join(f'{v * scale:.3f}' for v in c[:3]) + f' {c[3]:.3f}'


# ------------------------------------------------------------------------------------- SDF
def render_sdf(template: str, robot: RobotSpec, fleet: Fleet) -> str:
    color = fleet.color(robot.role)
    out = (template.replace('@NS@', robot.name)
           .replace('@ROLE_RGBA@', _rgba(color))
           .replace('@ROLE_AMBIENT@', _rgba(color, 0.7))
           .replace('@ROLE_EMISSIVE@', _rgba(color, 0.35))
           .replace('@SCAN_RATE@', f'{fleet.scan_rate_hz:g}'))
    leftover = re.findall(r'@[A-Z_]+@', out)
    if leftover:
        raise ValueError(f'unfilled placeholders in robot SDF template: {sorted(set(leftover))}')
    return out


def sdf_template_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('hospital_swarm_gazebo'), 'models',
                        'turtlebot3_waffle_swarm', 'model.sdf.template')


# ------------------------------------------------------------------------------------ URDF
_BEACON = """
  <!-- hospital swarm: role beacon (same pose as in the Gazebo model) -->
  <material name="role_colour">
    <color rgba="{rgba}"/>
  </material>
  <joint name="role_beacon_joint" type="fixed">
    <parent link="base_scan"/>
    <child link="role_beacon"/>
    <origin xyz="0 0 0.073" rpy="0 0 0"/>
  </joint>
  <link name="role_beacon">
    <visual>
      <geometry><cylinder radius="0.045" length="0.05"/></geometry>
      <material name="role_colour"/>
    </visual>
  </link>
"""


def render_urdf(base_urdf: str, robot: RobotSpec, fleet: Fleet) -> str:
    """
    Recolour the chassis with the role colour and add the beacon link.

    Frames stay unprefixed here; robot_state_publisher adds "<name>/" via frame_prefix.
    """
    color = _rgba(fleet.color(robot.role))
    start = base_urdf.find('<link name="base_link">')
    end = base_urdf.find('</link>', start)
    if start < 0 or end < 0:
        raise ValueError('TurtleBot3 URDF has no base_link')
    link = re.sub(r'<material name="[^"]*"\s*/>', '<material name="role_colour"/>',
                  base_urdf[start:end], count=1)
    urdf = base_urdf[:start] + link + base_urdf[end:]
    close = urdf.rfind('</robot>')
    return urdf[:close] + _BEACON.format(rgba=color) + urdf[close:]


def base_urdf_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'urdf',
                        'turtlebot3_waffle.urdf')


# ---------------------------------------------------------------------------------- bridge
def bridge_entries(robot: RobotSpec, fleet: Fleet) -> list[dict[str, str]]:
    """ros_gz_bridge entries for one robot. gz topic names match the SDF template."""
    ns = f'/{robot.name}'
    twist = 'geometry_msgs/msg/TwistStamped' if fleet.cmd_vel_stamped else \
        'geometry_msgs/msg/Twist'

    def entry(ros: str, gz: str, ros_type: str, gz_type: str, direction: str) -> dict[str, str]:
        return {'ros_topic_name': ros, 'gz_topic_name': gz, 'ros_type_name': ros_type,
                'gz_type_name': gz_type, 'direction': direction}

    return [
        entry(f'{ns}/cmd_vel', f'{ns}/cmd_vel', twist, 'gz.msgs.Twist', 'ROS_TO_GZ'),
        entry(f'{ns}/odom', f'{ns}/odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry',
              'GZ_TO_ROS'),
        entry('/tf', f'{ns}/tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V', 'GZ_TO_ROS'),
        entry(f'{ns}/scan', f'{ns}/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan',
              'GZ_TO_ROS'),
        entry(f'{ns}/imu', f'{ns}/imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', 'GZ_TO_ROS'),
        entry(f'{ns}/joint_states', f'{ns}/joint_states', 'sensor_msgs/msg/JointState',
              'gz.msgs.Model', 'GZ_TO_ROS'),
    ]
