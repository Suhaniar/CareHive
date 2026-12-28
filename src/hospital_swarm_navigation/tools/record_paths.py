#!/usr/bin/env python3
"""
Record planned paths and driven paths while robots navigate. Stop with Ctrl-C.

  python3 record_paths.py [robot_1 robot_2 ...] [--output DIR]

Start the simulation (nav:=robot_N) first. Writes two CSV files to
test_results/data/<date>_<time>/, all in metres and radians in the `map` frame. `plan` links them;
one goal can need more than one plan.

  planned.csv  every point of every planned path
  driven.csv   10 times a second while a robot has a goal: true_* is the position in Gazebo,
               est_* is where the robot thinks it is
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
from functools import partial
from math import atan2, hypot
from pathlib import Path
import re
import subprocess

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_prefix
from hospital_swarm_navigation.places import load_places
from nav_msgs.msg import Path as PathMsg
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

GZ_TOPIC = '/world/hospital_floor/dynamic_pose/info'
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_of(transform) -> tuple[float, float, float]:
    at, q = transform.translation, transform.rotation
    return at.x, at.y, atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def gazebo_order() -> list[str]:
    """Return the entity names in the order of GZ_TOPIC; the ROS bridge drops the names."""
    out = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', GZ_TOPIC], capture_output=True,
                         text=True, timeout=15).stdout
    return re.findall(r'name: "([^"]+)"', out)


class Recorder(Node):
    """Write planned.csv and driven.csv."""

    def __init__(self, robots: list[str], folder: Path) -> None:
        super().__init__('path_recorder',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        order = gazebo_order()
        self._index = {robot: order.index(robot) for robot in robots}
        self._places = load_places()
        self._true: dict[str, tuple[float, float, float]] = {}
        self._plan = dict.fromkeys(robots, 0)
        self._goal = dict.fromkeys(robots, '')
        self._active = dict.fromkeys(robots, False)
        self._plans = 0
        self._files = [open(folder / name, 'w', newline='', encoding='utf-8')
                       for name in ('planned.csv', 'driven.csv')]
        self._planned, self._driven = (csv.writer(f) for f in self._files)
        self._planned.writerow(['plan', 'robot', 'goal', 'time', 'point', 'x', 'y', 'yaw'])
        self._driven.writerow(['plan', 'robot', 'goal', 'time', 'true_x', 'true_y', 'true_yaw',
                               'est_x', 'est_y', 'est_yaw'])
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self.create_subscription(TFMessage, '/recorder/truth', self._on_truth,
                                 qos_profile_sensor_data)
        for robot in robots:
            self.create_subscription(PathMsg, f'/{robot}/nav_path',
                                     partial(self._on_path, robot), LATCHED)
            self.create_subscription(GoalStatusArray,
                                     f'/{robot}/navigate_to_pose/_action/status',
                                     partial(self._on_status, robot), LATCHED)
        self.create_timer(0.1, self._on_tick)

    def _on_truth(self, msg: TFMessage) -> None:
        for robot, index in self._index.items():
            self._true[robot] = pose_of(msg.transforms[index].transform)

    def _on_status(self, robot: str, msg: GoalStatusArray) -> None:
        self._active[robot] = any(s.status in ACTIVE for s in msg.status_list)
        if not self._active[robot]:
            self._plan[robot] = 0  # the next goal starts with a new plan

    def _on_path(self, robot: str, msg: PathMsg) -> None:
        self._plans += 1
        end = msg.poses[-1].pose.position
        near = min(self._places.values(), key=lambda p: hypot(p.x - end.x, p.y - end.y))
        close = hypot(near.x - end.x, near.y - end.y) < 0.2
        self._goal[robot] = near.name if close else f'({end.x:.2f}, {end.y:.2f})'
        self._plan[robot] = self._plans
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        for i, pose in enumerate(msg.poses):
            at, q = pose.pose.position, pose.pose.orientation
            self._planned.writerow([self._plans, robot, self._goal[robot], f'{stamp:.2f}', i,
                                    f'{at.x:.4f}', f'{at.y:.4f}',
                                    f'{2.0 * atan2(q.z, q.w):.4f}'])
        self._files[0].flush()
        print(f'plan {self._plans}: {robot} to {self._goal[robot]}', flush=True)

    def _on_tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        for robot, plan in self._plan.items():
            if not (plan and self._active[robot] and robot in self._true):
                continue
            try:
                estimate = pose_of(self._tf.lookup_transform(
                    'map', f'{robot}/base_footprint', Time()).transform)
            except TransformException:
                continue
            self._driven.writerow([plan, robot, self._goal[robot], f'{now:.2f}',
                                   *(f'{v:.4f}' for v in (*self._true[robot], *estimate))])
        self._files[1].flush()

    def close(self) -> None:
        for file in self._files:
            file.close()


def main() -> None:
    parser = argparse.ArgumentParser(description='Record planned and driven paths.')
    parser.add_argument('robots', nargs='*', default=['robot_1'])
    parser.add_argument('--output', type=Path,
                        default=Path.home() / 'capstone_ws/test_results/data')
    args = parser.parse_args()
    folder = args.output / datetime.now().strftime('%Y-%m-%d_%H-%M-%S')

    rclpy.init()
    folder.mkdir(parents=True)
    node = Recorder(args.robots, folder)
    bridge = subprocess.Popen(
        # Not through `ros2 run`: that would leave the bridge running when it is stopped.
        [str(Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'),
         f'{GZ_TOPIC}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V', '--ros-args',
         '-r', f'{GZ_TOPIC}:=/recorder/truth', '-r', '__node:=recorder_bridge'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f'recording {", ".join(args.robots)} to {folder}', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.terminate()
        bridge.wait(timeout=5)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
