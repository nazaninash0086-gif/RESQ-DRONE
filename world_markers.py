#!/usr/bin/env python3
"""Publish a semantic RViz map of the RESQ-DRONE disaster scene.

RViz cannot see arbitrary Gazebo geometry by itself. This node exports the
important scene elements (zones, collapsed structures, rubble, targets, landing
pad) as latched visualization markers, plus the drone path recorded by the
mission manager. It makes the RViz view self-explanatory.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class WorldMarkers(Node):
    def __init__(self):
        super().__init__('resq_world_markers')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_static = self.create_publisher(MarkerArray, '/resq/world_markers', latched)
        self.pub_path = self.create_publisher(Marker, '/resq/mission_path', latched)
        self.create_subscription(String, '/resq/mission/status', self.on_mission, 10)
        self.create_timer(1.0, self.publish_static)
        self.get_logger().info('World markers ready: /resq/world_markers, /resq/mission_path')

    @staticmethod
    def _stamp(msg):
        return msg

    def _marker(self, mid, mtype, x, y, z, sx, sy, sz, r, g, b, a=0.6, frame='world'):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'resq_world'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = float(sz)
        m.color.r = float(r)
        m.color.g = float(g)
        m.color.b = float(b)
        m.color.a = float(a)
        return m

    def _label(self, mid, x, y, z, text, r=1.0, g=1.0, b=1.0):
        m = self._marker(mid, Marker.TEXT_VIEW_FACING, x, y, z, 0.0, 0.0, 0.62, r, g, b, 0.95)
        m.ns = 'resq_labels'
        m.text = text
        return m

    def publish_static(self):
        arr = MarkerArray()
        mid = 1

        def add(mtype, x, y, z, sx, sy, sz, r, g, b, a, label=None):
            nonlocal mid
            arr.markers.append(self._marker(mid, mtype, x, y, z, sx, sy, sz, r, g, b, a))
            if label:
                arr.markers.append(self._label(500 + mid, x, y, z + 0.9, label))
            mid += 1

        # Reference ground and damaged road
        add(Marker.CUBE, 0, -10, 0.03, 60, 6, 0.05, 0.15, 0.16, 0.18, 0.55, 'DAMAGED ROAD')
        # Safe home / landing zone
        add(Marker.CYLINDER, -10, -2, 0.06, 4.4, 4.4, 0.12, 0.05, 0.75, 0.15, 0.85, 'SAFE LANDING / HOME')
        # Search zones
        add(Marker.CUBE, 6, 6, 0.05, 10, 8, 0.08, 1.0, 0.75, 0.05, 0.28, 'SEARCH ZONE ALPHA')
        add(Marker.CUBE, -6, 8, 0.05, 8, 6, 0.08, 1.0, 0.40, 0.10, 0.28, 'SEARCH ZONE BRAVO')
        # Restricted zone
        add(Marker.CUBE, 14, -4, 0.05, 6, 6, 0.08, 0.9, 0.08, 0.08, 0.35, 'RESTRICTED ZONE')
        # Damaged structures
        add(Marker.CUBE, 8, 5, 1.2, 4.2, 4.2, 2.4, 0.75, 0.10, 0.10, 0.55, 'COLLAPSED BUILDING A')
        add(Marker.CUBE, -6, 7, 1.5, 3.5, 3.0, 3.0, 0.90, 0.35, 0.10, 0.50, 'DAMAGED BUILDING B')
        add(Marker.CUBE, 2, 0, 1.0, 3.0, 0.3, 2.0, 0.65, 0.55, 0.40, 0.60, 'DAMAGED WALL')
        add(Marker.CUBE, -2, 3, 0.8, 2.5, 0.3, 1.6, 0.65, 0.55, 0.40, 0.60, 'TILTED WALL')
        # Rubble fields
        add(Marker.CUBE, 5, 4, 0.25, 2.2, 1.8, 0.5, 0.55, 0.40, 0.25, 0.70, 'RUBBLE PILE 1')
        add(Marker.CUBE, -5, 6.5, 0.2, 2.0, 1.5, 0.4, 0.55, 0.40, 0.25, 0.70, 'RUBBLE PILE 2')
        add(Marker.CUBE, 11, 2, 0.3, 2.2, 1.2, 0.6, 0.60, 0.60, 0.62, 0.70, 'BROKEN CONCRETE')
        # Rescue support
        add(Marker.CUBE, -12, -6, 0.7, 3.0, 2.2, 1.4, 0.95, 0.95, 0.95, 0.50, 'RESCUE TENT')
        # Human-shaped simulation targets (green spheres)
        add(Marker.SPHERE, 6.5, 6.5, 1.35, 0.3, 0.3, 0.3, 0.10, 0.90, 0.20, 0.95, 'SIM TARGET 1')
        add(Marker.SPHERE, -5.5, 8.5, 0.65, 0.3, 0.3, 0.3, 0.10, 0.90, 0.20, 0.95, 'SIM TARGET 2')

        self.pub_static.publish(arr)

    def on_mission(self, msg: String):
        try:
            status = json.loads(msg.data)
        except Exception:
            return
        pts = status.get('path_points', [])
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'resq_path'
        m.id = 900
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.12
        m.color.r = 0.05
        m.color.g = 0.70
        m.color.b = 1.0
        m.color.a = 0.95
        for p in pts:
            m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2]) + 0.15))
        self.pub_path.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = WorldMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
