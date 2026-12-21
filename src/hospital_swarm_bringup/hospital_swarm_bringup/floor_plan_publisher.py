"""
Publish the hospital floor plan as a latched MarkerArray for RViz.

The LiDAR only reaches 3.5 m, so without this RViz shows the robots in an empty grid. The plan
comes from hospital_swarm_gazebo/worlds/<world>_layout.yaml, which tools/generate_world.py
writes from the same data as the Gazebo world, so the two cannot drift apart.
"""

from __future__ import annotations

import os

from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def default_layout_file() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('hospital_swarm_gazebo'), 'worlds',
                        'hospital_floor_layout.yaml')


def build_markers(layout: dict, stamp=None) -> MarkerArray:
    """Turn the layout YAML into floor, wall and label markers."""
    frame = layout.get('frame_id', 'map')
    out = MarkerArray()

    def marker(ns: str, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = frame
        if stamp is not None:
            m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    for i, area in enumerate(layout.get('areas', [])):
        # Cast: an int assigned to a float64 field serialises as 0.0 in rclpy.
        x0, y0, x1, y1 = (float(v) for v in area['rect'])
        m = marker('areas', i, Marker.CUBE)
        m.pose.position.x, m.pose.position.y = (x0 + x1) / 2, (y0 + y1) / 2
        m.pose.position.z = -0.02
        m.scale.x, m.scale.y, m.scale.z = x1 - x0, y1 - y0, 0.01
        r, g, b, _ = (float(v) for v in area['rgba'])
        m.color = ColorRGBA(r=r * 0.55, g=g * 0.55, b=b * 0.55, a=1.0)
        out.markers.append(m)
        if area.get('text'):
            t = marker('labels', i, Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y = (float(v) for v in area['label_xy'])
            t.pose.position.z = 0.5
            t.scale.z = 0.6
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
            t.text = area['text']
            out.markers.append(t)

    for i, (cx, cy, sx, sy, h) in enumerate(layout.get('walls_xy_size', [])):
        m = marker('walls', i, Marker.CUBE)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(cx), float(cy), 0.1
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), 0.2
        m.color = ColorRGBA(r=0.85, g=0.86, b=0.88, a=1.0)
        out.markers.append(m)

    docks = marker('docks', 0, Marker.LINE_LIST)
    docks.scale.x = 0.04
    docks.color = ColorRGBA(r=0.95, g=0.79, b=0.30, a=1.0)
    for dx, dy in ((float(a), float(b)) for a, b in layout.get('docks', [])):
        c = [(dx - 0.4, dy - 0.5), (dx + 0.4, dy - 0.5),
             (dx + 0.4, dy + 0.4), (dx - 0.4, dy + 0.4)]
        for a, b in zip(c, c[1:] + c[:1]):
            docks.points += [Point(x=a[0], y=a[1], z=0.0), Point(x=b[0], y=b[1], z=0.0)]
    out.markers.append(docks)
    return out


class FloorPlanPublisher(Node):
    """Latched publisher of the floor plan markers."""

    def __init__(self) -> None:
        super().__init__('floor_plan_publisher')
        self.declare_parameter('layout_file', default_layout_file(),
                               ParameterDescriptor(description='Floor layout YAML'))
        path = self.get_parameter('layout_file').value
        with open(path, encoding='utf-8') as f:
            layout = yaml.safe_load(f)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(MarkerArray, '/hospital/floor_plan', qos)
        msg = build_markers(layout)
        self._pub.publish(msg)
        self.get_logger().info(f'floor plan: {len(msg.markers)} markers from {path}')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FloorPlanPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or SIGTERM from ros2 launch: shut down quietly
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
