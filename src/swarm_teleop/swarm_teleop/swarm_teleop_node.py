"""
One joystick, many robots.

Subscribes to /joy and publishes to /<robot>/cmd_vel for the selected robot (or every robot in
"all" mode). See config/xbox.yaml in hospital_swarm_bringup for the mapping and the README for
the behaviour. The robot list and the cmd_vel type come from robots.yaml through the launch file.
"""

from __future__ import annotations

from typing import Any

from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from swarm_teleop.node_runner import run_node
from swarm_teleop.teleop_core import Command, Mapping, TeleopCore

# name -> (default, description); the default type is the parameter type.
PARAMS: dict[str, tuple[Any, str]] = {
    'robots': (['robot_1', 'robot_2', 'robot_3'], 'Robot namespaces, in robots.yaml order'),
    'cmd_vel_stamped': (True, 'Publish TwistStamped (true) or Twist (false)'),
    'publish_rate_hz': (20.0, 'Command rate while the deadman is held [Hz]'),
    'joy_timeout_s': (0.5, 'Stop every robot if /joy is silent this long [s]'),
    'zero_burst': (3, 'Zero commands sent per stop before going quiet'),
    'deadzone': (0.1, 'Stick deadzone (0..1)'),
    'axis_linear': (1, 'Axis index for linear x'),
    'axis_angular': (0, 'Axis index for angular z'),
    'axis_linear_sign': (1.0, 'Sign applied to the linear axis'),
    'axis_angular_sign': (1.0, 'Sign applied to the angular axis'),
    'normal_linear': (0.13, 'Max linear speed, normal mode [m/s]'),
    'normal_angular': (0.9, 'Max angular speed, normal mode [rad/s]'),
    'turbo_linear': (0.26, 'Max linear speed, turbo [m/s]'),
    'turbo_angular': (1.8, 'Max angular speed, turbo [rad/s]'),
    'button_deadman': (9, 'Hold to drive (LB)'),
    'button_turbo': (10, 'Hold for turbo (RB)'),
    'button_select': ([0, 1, 2], 'Buttons selecting robots[0], robots[1], ... (A, B, X)'),
    'button_all': (3, 'Drive all robots together (Y)'),
    'button_cycle_prev': (13, 'Select previous robot (D-pad left)'),
    'button_cycle_next': (14, 'Select next robot (D-pad right)'),
    'axis_dpad_x': (-1, 'D-pad x axis for drivers that report it as an axis; -1 = unused'),
    'button_estop': (4, 'Emergency stop all, latched (Back/View)'),
    'button_estop_release': (6, 'Release the emergency stop (Start/Menu)'),
}


class SwarmTeleop(Node):
    """Routes one controller to the selected robot's cmd_vel."""

    def __init__(self) -> None:
        super().__init__('swarm_teleop_node')
        for name, (default, desc) in PARAMS.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=desc))
        p = {name: self.get_parameter(name).value for name in PARAMS}

        robots = [str(r) for r in p['robots']]
        mapping = Mapping(**{k: (tuple(v) if k == 'button_select' else v)
                             for k, v in p.items()
                             if k in Mapping.__dataclass_fields__})
        self.core = TeleopCore(robots, mapping)
        self.stamped = bool(p['cmd_vel_stamped'])

        msg_type = TwistStamped if self.stamped else Twist
        self.pubs = {r: self.create_publisher(msg_type, f'/{r}/cmd_vel', 10) for r in robots}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.active_pub = self.create_publisher(String, '/teleop/active_robot', latched)
        self.estop_pub = self.create_publisher(Bool, '/teleop/estop', latched)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        # Joystick liveness is wall-clock, not sim time: a paused or slow sim must not hide a
        # dead controller, and a stalled /clock must not stop the watchdog.
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / float(p['publish_rate_hz']), self._on_tick, clock=self.steady)

        self._last_selection = ''
        self._last_estop: bool | None = None
        self._publish_selection()
        self._publish_estop()
        self.get_logger().info(
            f'swarm teleop ready: robots={robots}, cmd_vel '
            f'{"TwistStamped" if self.stamped else "Twist"}. Hold LB to drive; '
            'A/B/X select, Y = all, D-pad cycles, Back = e-stop, Start = release.')

    def _now(self) -> float:
        return self.steady.now().nanoseconds * 1e-9

    def _on_joy(self, msg: Joy) -> None:
        self._send(self.core.on_joy(msg.axes, msg.buttons, self._now()))

    def _on_tick(self) -> None:
        self._send(self.core.on_tick(self._now()))

    def _send(self, cmds: list[Command]) -> None:
        for cmd in cmds:
            self.pubs[cmd.robot].publish(self._msg(cmd))
        for line in self.core.events:
            if line.startswith('EMERGENCY') or line.startswith('no /joy'):
                self.get_logger().warn(line)
            elif not line.startswith('driving'):
                self.get_logger().info(line)
        self.core.events.clear()
        self._publish_selection()
        self._publish_estop()

    def _publish_selection(self) -> None:
        sel = self.core.selection
        if sel != self._last_selection:
            self._last_selection = sel
            self.active_pub.publish(String(data=sel))
            self.get_logger().info(f'active robot: {sel}')

    def _publish_estop(self) -> None:
        if self.core.estop != self._last_estop:
            self._last_estop = self.core.estop
            self.estop_pub.publish(Bool(data=self.core.estop))

    def _msg(self, cmd: Command) -> Twist | TwistStamped:
        twist = Twist()
        twist.linear.x = cmd.linear
        twist.angular.z = cmd.angular
        if not self.stamped:
            return twist
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = f'{cmd.robot}/base_footprint'
        out.twist = twist
        return out

    def stop_all(self) -> None:
        for robot in self.core.robots:
            self.pubs[robot].publish(self._msg(Command(robot, 0.0, 0.0)))


def main(args: list[str] | None = None) -> None:
    # on_stop: a robot that is moving when teleop is stopped must not keep its last command
    run_node(SwarmTeleop, args, on_stop=SwarmTeleop.stop_all)


if __name__ == '__main__':
    main()
