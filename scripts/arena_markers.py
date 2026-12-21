#!/usr/bin/env python3
"""Publikasikan arena dan objek ke RViz tanpa garis lintasan."""
import json
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

COL = {
    'green': (0.10, 0.70, 0.20), 'red': (0.85, 0.10, 0.10), 'blue': (0.10, 0.25, 0.90),
    'stone': (0.62, 0.60, 0.56), 'stone_dark': (0.45, 0.43, 0.40), 'roof': (0.60, 0.12, 0.10),
    'dark': (0.07, 0.07, 0.07), 'gold': (0.90, 0.70, 0.10), 'wood': (0.35, 0.20, 0.10),
    'floor': (0.80, 0.80, 0.77), 'line': (0.02, 0.02, 0.02), 'grass': (0.25, 0.45, 0.20),
    'white': (0.95, 0.95, 0.95),
}


def set_color(m, name):
    m.color.r, m.color.g, m.color.b = COL[name]
    m.color.a = 1.0


def cone_points(r, length, seg=20):
    pts = []
    apex = Point(x=0.0, y=0.0, z=float(length / 2))
    ring = [(r * math.cos(2 * math.pi * k / seg), r * math.sin(2 * math.pi * k / seg)) for k in range(seg + 1)]
    for (x1, y1), (x2, y2) in zip(ring[:-1], ring[1:]):
        a = Point(x=float(x1), y=float(y1), z=float(-length / 2))
        b = Point(x=float(x2), y=float(y2), z=float(-length / 2))
        pts += [apex, a, b, apex, b, a]  # dua sisi
    return pts


class ArenaMarkers(Node):
    def __init__(self):
        super().__init__('arena_markers')
        path = os.path.join(get_package_share_directory('uts_lambo_sim_v6'), 'config', 'layout.json')
        with open(path) as f:
            self.layout = json.load(f)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, 'arena_markers', qos)
        msg = self.build()
        self.pub.publish(msg)
        self.get_logger().info(f'Arena dipublikasikan: {len(msg.markers)} marker pada /arena_markers')
        self.create_timer(2.0, lambda: self.pub.publish(self.build()))

    def build(self):
        arr = MarkerArray()
        for i, p in enumerate(self.layout['prims']):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id = p['kind'], i
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p['x']), float(p['y']), float(p['z'])
            m.pose.orientation.z = float(math.sin(p['yaw'] / 2))
            m.pose.orientation.w = float(math.cos(p['yaw'] / 2))
            s = [float(v) for v in p['size']]
            if p['kind'] == 'box':
                m.type = Marker.CUBE
                m.scale.x, m.scale.y, m.scale.z = s
            elif p['kind'] == 'cylinder':
                m.type = Marker.CYLINDER
                m.scale.x = m.scale.y = 2 * s[0]
                m.scale.z = s[1]
            elif p['kind'] == 'sphere':
                m.type = Marker.SPHERE
                m.scale.x = m.scale.y = m.scale.z = 2 * s[0]
            else:
                m.type = Marker.TRIANGLE_LIST
                m.scale.x = m.scale.y = m.scale.z = 1.0
                m.points = cone_points(s[0], s[1])
            set_color(m, p['color'])
            arr.markers.append(m)

        return arr


def main():
    rclpy.init()
    node = ArenaMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
