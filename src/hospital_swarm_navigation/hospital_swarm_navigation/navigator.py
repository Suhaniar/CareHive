"""
Drive one robot to a goal pose. Runs in the robot's namespace.

  navigate_to_pose (action) -> Nav2 planner -> LQR path following -> safety check -> cmd_vel

The robot stops, and plans again, when the LiDAR sees something on the path ahead. A goal ends
early when a newer goal arrives, when someone drives the robot by hand, or on the joystick's
emergency stop (/teleop/estop), which also refuses new goals until it is released.
"""

from __future__ import annotations

from collections import deque
from dataclasses import fields
from math import cos, hypot, inf, sin

from geometry_msgs.msg import PoseStamped, Quaternion, Twist, TwistStamped
from hospital_swarm_navigation.lqr import LqrConfig, Path, path_clearance, PathFollower
from hospital_swarm_navigation.node_runner import run_node
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Path as PathMsg
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

RATE_HZ = 20.0
# name -> (default, description); the LQR's own parameters are the fields of LqrConfig.
PARAMS: dict[str, tuple[float, str]] = {
    'goal_tolerance': (0.15, 'Largest distance from the goal at the end [m]'),
    'half_width': (0.19, 'Clearance needed on both sides of the path [m]'),
    'stop_distance': (0.30, 'Stop for an obstacle this near along the path [m]'),
    'slow_distance': (0.80, 'Slow down for an obstacle this near along the path [m]'),
    'look_ahead': (2.0, 'Plan again for an obstacle this near along the path [m]'),
    'max_lateral': (0.35, 'Plan again when this far from the path [m]'),
    'replan_period': (2.0, 'Shortest time between two plans [s]'),
    'blocked_timeout': (30.0, 'Give up after standing still this long [s]'),
    'sensor_timeout': (1.0, 'Stop if the scan or the position is older than this [s]'),
}
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q: Quaternion) -> float:
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def scan_points(scan: LaserScan) -> np.ndarray:
    """Return the hits of a scan as x, y in the LiDAR's frame."""
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    hit = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
    return np.c_[ranges[hit] * np.cos(angles[hit]), ranges[hit] * np.sin(angles[hit])]


def move(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    """Transform points from a frame at (x, y, yaw) to its parent."""
    c, s = cos(yaw), sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


class Navigator(Node):
    """Action server that follows Nav2's path with the LQR controller."""

    def __init__(self) -> None:
        super().__init__('navigator')

        def declare(name: str, default: float | bool, text: str) -> float | bool:
            self.declare_parameter(name, default, ParameterDescriptor(description=text))
            return self.get_parameter(name).value

        self._cfg = LqrConfig(**{f.name: declare(f.name, f.default, 'See LqrConfig in lqr.py')
                                 for f in fields(LqrConfig)})
        self._p = {name: declare(name, *spec) for name, spec in PARAMS.items()}
        self._stamped = declare('cmd_vel_stamped', True, 'TwistStamped (true) or Twist (false)')
        self._base = f'{self.get_namespace().strip("/")}/base_footprint'

        self._goal: ServerGoalHandle | None = None
        self._follower: PathFollower | None = None
        self._aligning = False
        self._planning = False
        self._plan_due = False
        self._new = False
        self._last_plan = self._started = self._last_moved = self.get_clock().now()
        self._last_pose = (0.0, 0.0, 0.0)
        self._estop = False
        self._points = np.zeros((0, 2))
        self._scan_time: Time | None = None
        self._zeros = 0
        self._sent: deque = deque(maxlen=40)

        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        twist = TwistStamped if self._stamped else Twist
        self._cmd = self.create_publisher(twist, 'cmd_vel', 10)
        self._path = self.create_publisher(PathMsg, 'nav_path', LATCHED)
        self.create_subscription(twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/teleop/estop', self._on_estop, LATCHED)
        self._planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self._server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', execute_callback=self._report,
            goal_callback=self._on_goal, handle_accepted_callback=self._on_accepted,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(1.0 / RATE_HZ, self._on_tick)
        self.get_logger().info('ready for goals')

    # ------------------------------------------------------------------ goals
    def _on_goal(self, goal: NavigateToPose.Goal) -> GoalResponse:
        frame = goal.pose.header.frame_id
        if self._estop or frame != 'map':
            why = 'the emergency stop is on' if self._estop else f'its frame is {frame!r}, not map'
            self.get_logger().warn(f'goal refused: {why}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_accepted(self, handle: ServerGoalHandle) -> None:
        if self._goal is not None:
            self._finish('replaced by a new goal')
        # The goal is worked on in _on_tick; _finish() then lets rclpy "execute" it, which only
        # reports the result. A blocking execute callback would need threads and locks.
        self._goal = handle
        self._follower = None
        self._aligning = False
        self._started = self._last_moved = self.get_clock().now()
        self._new = True
        at = handle.request.pose.pose.position
        self.get_logger().info(f'new goal ({at.x:.2f}, {at.y:.2f})')

    def _finish(self, problem: str = '', stop: bool = True) -> None:
        """End the current goal; an empty problem means that it was reached."""
        if stop:
            self._stop()
        handle, self._goal, self._follower = self._goal, None, None
        if problem:
            self.get_logger().warn(f'goal ended: {problem}')
        else:
            self.get_logger().info('goal reached')
        handle.execute(lambda h: self._report(h, problem))

    @staticmethod
    def _report(handle: ServerGoalHandle, problem: str = '') -> NavigateToPose.Result:
        if handle.is_cancel_requested:
            handle.canceled()
        elif problem:
            handle.abort()
        else:
            handle.succeed()
        return NavigateToPose.Result(error_msg=problem)

    # ------------------------------------------------------------------ inputs
    def _on_scan(self, scan: LaserScan) -> None:
        try:
            at = self._tf.lookup_transform('map', scan.header.frame_id, Time()).transform
        except TransformException:
            return
        self._points = move(scan_points(scan), at.translation.x, at.translation.y,
                            yaw_of(at.rotation))
        self._scan_time = Time.from_msg(scan.header.stamp)

    def _on_estop(self, msg: Bool) -> None:
        self._estop = msg.data
        if self._estop and self._goal is not None:
            self._finish('emergency stop')

    def _on_cmd_vel(self, msg: Twist | TwistStamped) -> None:
        """Give way to anyone else who drives this robot."""
        key = self._key(msg)
        moving = key[-2] != 0.0 or key[-1] != 0.0
        if self._goal is not None and moving and key not in self._sent:
            self._finish('someone is driving the robot by hand', stop=False)

    def _key(self, msg: Twist | TwistStamped) -> tuple:
        twist = msg.twist if self._stamped else msg
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec) if self._stamped else ()
        return *stamp, twist.linear.x, twist.angular.z

    # ------------------------------------------------------------------ planning
    def _plan(self) -> None:
        if self._planning or not self._planner.server_is_ready():
            return
        self._planning, self._plan_due, self._new = True, False, False
        self._last_plan = self.get_clock().now()
        goal = self._goal
        request = ComputePathToPose.Goal(goal=goal.request.pose, planner_id='GridBased')

        def on_result(future) -> None:
            self._planning = False
            if goal is self._goal:
                self._on_path(future.result().result)

        def on_response(future) -> None:
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(on_result)
            else:
                self._planning = False

        self._planner.send_goal_async(request).add_done_callback(on_response)

    def _on_path(self, result: ComputePathToPose.Result) -> None:
        points = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses]
        if result.error_code or not points:
            self.get_logger().warn(f'no path: {result.error_msg or result.error_code}',
                                   throttle_duration_sec=5.0)
            return
        end = self._goal.request.pose.pose.position
        path = Path(np.array([*points, (end.x, end.y)]))
        speed, turn = self._sent[-1][-2:] if self._sent else (0.0, 0.0)
        self._follower = PathFollower(path, self._cfg, speed, turn)
        self._aligning = False
        self._publish_path(path)
        self.get_logger().info(f'path of {path.length:.1f} m')

    def _publish_path(self, path: Path) -> None:
        msg = PathMsg()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for (x, y), yaw in zip(path.points, path.heading):
            pose = PoseStamped(header=msg.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = sin(yaw / 2.0), cos(yaw / 2.0)
            msg.poses.append(pose)
        self._path.publish(msg)

    # ------------------------------------------------------------------ control
    def _pose(self) -> tuple[float, float, float] | None:
        """Return the robot's pose in the map, or None if it is unknown or too old."""
        try:
            tf = self._tf.lookup_transform('map', self._base, Time())
        except TransformException:
            return None
        if self._age(Time.from_msg(tf.header.stamp)) > self._p['sensor_timeout']:
            return None
        at = tf.transform
        return at.translation.x, at.translation.y, yaw_of(at.rotation)

    def _age(self, stamp: Time) -> float:
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _on_tick(self) -> None:
        if self._goal is None:
            if self._zeros > 0:
                self._zeros -= 1
                self._send(0.0, 0.0)
            return
        if self._goal.is_cancel_requested:
            self._finish('cancelled')
            return
        pose = self._pose()
        fresh = self._scan_time is not None and \
            self._age(self._scan_time) < self._p['sensor_timeout']
        if pose is None or not fresh:
            self.get_logger().warn('waiting for the LiDAR and the position',
                                   throttle_duration_sec=5.0)
            self._send(0.0, 0.0)
        else:
            self._drive(*pose)
        if self._goal is not None and self._age(self._last_moved) > self._p['blocked_timeout']:
            self._finish('the robot is stuck: no free path, or no position')

    def _drive(self, x: float, y: float, yaw: float) -> None:
        if hypot(x - self._last_pose[0], y - self._last_pose[1]) > 0.05 or \
                abs(yaw - self._last_pose[2]) > 0.2:
            self._last_pose, self._last_moved = (x, y, yaw), self.get_clock().now()
        # A new goal is planned at once, later plans at most every replan_period.
        waited = self._age(self._last_plan) > self._p['replan_period']
        if (self._plan_due or self._follower is None) and (waited or self._new):
            self._plan()
        if self._follower is None:
            self._send(0.0, 0.0)
            return

        goal = self._goal.request.pose.pose
        dt = 1.0 / RATE_HZ
        if self._aligning:
            turn, done = self._follower.align(yaw, yaw_of(goal.orientation), dt)
            self._send(0.0, turn)
            if done:
                miss = hypot(x - goal.position.x, y - goal.position.y)
                self._finish('' if miss <= self._p['goal_tolerance']
                             else f'stopped {miss:.2f} m from the goal')
            return

        clear = path_clearance(self._follower.path, self._follower.progress,
                               self._p['look_ahead'], self._points, self._p['half_width'])
        stop, slow = self._p['stop_distance'], self._p['slow_distance']
        limit = inf if clear > slow else self._cfg.max_speed * max(0.0, (clear - stop)
                                                                   / (slow - stop))
        out = self._follower.step(x, y, yaw, dt, limit)
        self._send(out.speed, out.turn)
        self._plan_due = clear < inf or abs(out.lateral) > self._p['max_lateral']
        self._aligning = out.at_end
        self._feedback(x, y, yaw, out.remaining)

    def _feedback(self, x: float, y: float, yaw: float, remaining: float) -> None:
        msg = NavigateToPose.Feedback()
        msg.current_pose.header.frame_id = 'map'
        msg.current_pose.header.stamp = self.get_clock().now().to_msg()
        msg.current_pose.pose.position.x, msg.current_pose.pose.position.y = x, y
        msg.current_pose.pose.orientation.z = sin(yaw / 2.0)
        msg.current_pose.pose.orientation.w = cos(yaw / 2.0)
        msg.distance_remaining = float(remaining)
        msg.navigation_time = (self.get_clock().now() - self._started).to_msg()
        msg.estimated_time_remaining = Duration(
            seconds=remaining / self._cfg.max_speed).to_msg()
        self._goal.publish_feedback(msg)

    def _send(self, speed: float, turn: float) -> None:
        msg = TwistStamped() if self._stamped else Twist()
        twist = msg.twist if self._stamped else msg
        twist.linear.x, twist.angular.z = float(speed), float(turn)
        if self._stamped:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._base
        self._sent.append(self._key(msg))
        self._cmd.publish(msg)

    def _stop(self) -> None:
        """Send a few zeros and then go quiet, so that the joystick can drive this robot."""
        self._send(0.0, 0.0)
        self._zeros = 3


def main(args: list[str] | None = None) -> None:
    run_node(Navigator, args, on_stop=lambda node: node._stop())


if __name__ == '__main__':
    main()
