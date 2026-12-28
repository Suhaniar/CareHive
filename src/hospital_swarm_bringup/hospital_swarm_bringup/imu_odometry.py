"""
Give SLAM an odometry with the distance from the wheels and the heading from the IMU.

A real TurtleBot3 does this in its driver (turtlebot3_node, odometry.use_imu). Gazebo's wheel
odometry also integrates the heading from the wheels, which is off by 6 deg after a drive through
every room. SLAM cannot repair that everywhere: in a doorway or in the middle of the charging bay
the 3.5 m LiDAR sees almost nothing, and one wrong heading there twists the rest of the map.

Runs in the namespace of the robot that is mapping. It reads `odom` and `imu` and publishes the
transform <parent_frame> -> <ns>/odom: the spawn pose, plus the heading correction so far. The
`odom` topic and <ns>/odom -> <ns>/base_footprint stay as Gazebo publishes them.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, sin

from geometry_msgs.msg import Quaternion, TransformStamped
from hospital_swarm_bringup.node_runner import run_node
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


@dataclass(frozen=True)
class Pose2:
    """Position [m] and heading [rad] on the floor."""

    x: float
    y: float
    yaw: float

    def __mul__(self, other: Pose2) -> Pose2:
        """Chain two transforms: (a -> b) * (b -> c) = a -> c."""
        c, s = cos(self.yaw), sin(self.yaw)
        return Pose2(self.x + c * other.x - s * other.y, self.y + s * other.x + c * other.y,
                     wrap(self.yaw + other.yaw))

    def inverse(self) -> Pose2:
        c, s = cos(self.yaw), sin(self.yaw)
        return Pose2(-c * self.x - s * self.y, s * self.x - c * self.y, wrap(-self.yaw))


def wrap(angle: float) -> float:
    return atan2(sin(angle), cos(angle))


def yaw_of(q: Quaternion) -> float:
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ImuOdometry:
    """Add up the wheel distance along the IMU heading, from a known start pose."""

    def __init__(self, start: Pose2) -> None:
        self._pose = start
        self._wheel: Pose2 | None = None
        self._imu_offset = 0.0

    def update(self, wheel: Pose2, imu_yaw: float) -> Pose2:
        """Return the pose for a wheel odometry pose and the IMU yaw at the same moment."""
        last, self._wheel = self._wheel, wheel
        if last is None:
            self._pose = self._pose * wheel
            self._imu_offset = self._pose.yaw - imu_yaw  # only changes of the IMU yaw count
            return self._pose
        along = last.yaw + wrap(wheel.yaw - last.yaw) / 2.0
        distance = (wheel.x - last.x) * cos(along) + (wheel.y - last.y) * sin(along)
        yaw = wrap(imu_yaw + self._imu_offset)
        along = self._pose.yaw + wrap(yaw - self._pose.yaw) / 2.0
        self._pose = Pose2(self._pose.x + distance * cos(along),
                           self._pose.y + distance * sin(along), yaw)
        return self._pose


class ImuOdometryNode(Node):
    """Publish <parent_frame> -> <ns>/odom for every wheel odometry message."""

    def __init__(self) -> None:
        super().__init__('imu_odometry')

        def declare(name: str, default: float | str, description: str) -> float | str:
            self.declare_parameter(name, default, ParameterDescriptor(description=description))
            return self.get_parameter(name).value

        start = Pose2(declare('x', 0.0, 'Spawn x in the parent frame [m]'),
                      declare('y', 0.0, 'Spawn y in the parent frame [m]'),
                      declare('yaw', 0.0, 'Spawn heading in the parent frame [rad]'))
        self._parent = declare('parent_frame', 'odom_imu', 'Frame SLAM uses as its odom frame')
        self._odometry = ImuOdometry(start)
        self._imu: Imu | None = None
        self._tf = TransformBroadcaster(self)
        # Best effort also matches a reliable publisher; only the newest IMU sample matters.
        best_effort = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(Imu, 'imu', self._on_imu,
                                 QoSProfile(depth=1, reliability=best_effort))
        self.create_subscription(Odometry, 'odom', self._on_odom,
                                 QoSProfile(depth=10, reliability=best_effort))

    def _on_imu(self, msg: Imu) -> None:
        self._imu = msg

    def _on_odom(self, msg: Odometry) -> None:
        if self._imu is None:
            return
        # The two sensors are not sampled at the same moment: turn the yaw on to the odom stamp.
        age = (Time.from_msg(msg.header.stamp)
               - Time.from_msg(self._imu.header.stamp)).nanoseconds * 1e-9
        imu_yaw = yaw_of(self._imu.orientation) + self._imu.angular_velocity.z * age

        at = msg.pose.pose
        wheel = Pose2(at.position.x, at.position.y, yaw_of(at.orientation))
        correction = self._odometry.update(wheel, imu_yaw) * wheel.inverse()

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self._parent
        tf.child_frame_id = msg.header.frame_id
        tf.transform.translation.x = correction.x
        tf.transform.translation.y = correction.y
        tf.transform.rotation.z = sin(correction.yaw / 2.0)
        tf.transform.rotation.w = cos(correction.yaw / 2.0)
        self._tf.sendTransform(tf)


def main(args: list[str] | None = None) -> None:
    run_node(ImuOdometryNode, args)


if __name__ == '__main__':
    main()
