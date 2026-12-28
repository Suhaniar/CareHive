"""
Send a robot to a named place and report how it goes. Ctrl-C stops the robot.

  ros2 run hospital_swarm_navigation goto robot_1 ISOLATION 1
  ros2 run hospital_swarm_navigation goto --list
"""

from __future__ import annotations

import argparse
from math import cos, sin
import sys

from action_msgs.msg import GoalStatus
from hospital_swarm_navigation.places import find_place, load_places, Place
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def go(node: Node, robot: str, place: Place) -> int:
    client = ActionClient(node, NavigateToPose, f'/{robot}/navigate_to_pose')
    if not client.wait_for_server(timeout_sec=10.0):
        print(f'{robot} has no navigator. Start one with: '
              f'ros2 launch hospital_swarm_bringup sim.launch.py nav:={robot}')
        return 1
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = place.x, place.y
    goal.pose.pose.orientation.z = sin(place.yaw / 2.0)
    goal.pose.pose.orientation.w = cos(place.yaw / 2.0)

    shown = [float('inf')]

    def on_feedback(msg: NavigateToPose.Impl.FeedbackMessage) -> None:
        left = msg.feedback.distance_remaining
        if left < shown[0] - 2.0 or left > shown[0] + 1.0:
            shown[0] = left
            print(f'  {left:.1f} m to go', flush=True)

    sent = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, sent)
    handle = sent.result()
    if not handle.accepted:
        print(f'{robot} refused the goal: is the emergency stop on?')
        return 1
    print(f'{robot} is going to {place.name}', flush=True)
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
    except KeyboardInterrupt:
        print(f'stopping {robot}', flush=True)
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=2.0)
        rclpy.spin_until_future_complete(node, result, timeout_sec=2.0)
        return 130
    if result.result().status == GoalStatus.STATUS_SUCCEEDED:
        print(f'{robot} arrived at {place.name}')
        return 0
    print(f'{robot} did not reach {place.name}: {result.result().result.error_msg}')
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description='Send a robot to a named place.')
    parser.add_argument('robot', nargs='?', help='robot name, e.g. robot_1')
    parser.add_argument('place', nargs='*', help='name on the sign, e.g. ISOLATION 1')
    parser.add_argument('--list', action='store_true', help='show every place and exit')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    places = load_places()
    if args.list:
        print('\n'.join(places))
        return 0
    if not args.robot or not args.place:
        parser.error('give a robot and a place, e.g. robot_1 ISOLATION 1')
    try:
        place = find_place(places, ' '.join(args.place))
    except KeyError as exc:
        parser.error(exc.args[0])

    # Python's own Ctrl-C handling, so the goal can still be cancelled afterwards.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('goto', namespace=args.robot)
    try:
        return go(node, args.robot, place)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
