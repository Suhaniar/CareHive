"""
Publish this robot's swarm role on <ns>/role (latched).

Phase 1: the role is a static launch parameter. Later phases replace the source of truth with
/swarm/leader; this topic then becomes derived, so consumers already read it as data.
Changing the `role` parameter at runtime (ros2 param set) republishes it.
"""

from __future__ import annotations

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

ROLES = ('master', 'slave')


class RolePublisher(Node):
    """Latched publisher of the robot's role."""

    def __init__(self) -> None:
        super().__init__('role_publisher')
        self.declare_parameter(
            'role', 'slave',
            ParameterDescriptor(description=f'Swarm role of this robot, one of {ROLES}.'))
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, 'role', qos)
        self.add_on_set_parameters_callback(self._on_params)
        self._publish(self.get_parameter('role').value)

    def _on_params(self, params: list[Parameter]) -> SetParametersResult:
        for p in params:
            if p.name == 'role':
                if p.value not in ROLES:
                    return SetParametersResult(successful=False,
                                               reason=f'role must be one of {ROLES}')
                self._publish(p.value)
        return SetParametersResult(successful=True)

    def _publish(self, role: str) -> None:
        if role not in ROLES:
            self.get_logger().error(f'invalid role {role!r}, expected one of {ROLES}')
            return
        self._pub.publish(String(data=role))
        self.get_logger().info(f'role: {role}')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RolePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or SIGTERM from ros2 launch: shut down quietly
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
