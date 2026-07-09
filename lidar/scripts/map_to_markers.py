#!/usr/bin/env python3
"""Publish /map occupancy grid as RViz Markers (avoids Map display GLSL bug on ARM)."""

import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker


class MapToMarkers(Node):
    def __init__(self):
        super().__init__('map_to_markers')
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self._pub = self.create_publisher(Marker, '/map_markers', 10)
        self._last_markers: list[Marker] = []
        self.create_timer(1.0, self._republish_last)
        self.get_logger().info('Publishing /map as /map_markers (Marker POINTS + LINE_STRIP)')

    def _on_map(self, msg: OccupancyGrid):
        self._last_markers = self._build_markers(msg)
        for marker in self._last_markers:
            self._pub.publish(marker)

    def _republish_last(self):
        if not self._last_markers:
            return
        stamp = self.get_clock().now().to_msg()
        for marker in self._last_markers:
            refreshed = copy.deepcopy(marker)
            refreshed.header.stamp = stamp
            self._pub.publish(refreshed)

    def _build_markers(self, msg: OccupancyGrid) -> list[Marker]:
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        width = msg.info.width
        height = msg.info.height
        total = width * height
        stamp = self.get_clock().now().to_msg()

        point_size = max(0.06, res * 1.5)
        free = self._empty_marker(msg, 'map_free', 0, stamp)
        occupied = self._empty_marker(msg, 'map_occupied', 1, stamp)
        unknown = self._empty_marker(msg, 'map_unknown', 2, stamp)
        for marker in (free, occupied, unknown):
            marker.type = Marker.POINTS
            marker.scale.x = point_size
            marker.scale.y = point_size

        has_known = False
        for row in range(height):
            for col in range(width):
                idx = row * width + col
                value = msg.data[idx]
                x = ox + (col + 0.5) * res
                y = oy + (row + 0.5) * res
                pt = Point(x=x, y=y, z=0.02)
                if value == 0:
                    has_known = True
                    free.points.append(pt)
                    free.colors.append(ColorRGBA(r=0.78, g=0.78, b=0.78, a=0.95))
                elif value > 50:
                    has_known = True
                    occupied.points.append(pt)
                    occupied.colors.append(ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0))
                elif total <= 8000:
                    unknown.points.append(pt)
                    unknown.colors.append(ColorRGBA(r=0.25, g=0.25, b=0.25, a=0.55))

        boundary = self._empty_marker(msg, 'map_boundary', 3, stamp)
        boundary.type = Marker.LINE_STRIP
        boundary.scale.x = max(0.08, res * 2.0)
        z = 0.03
        corners = [
            Point(x=ox, y=oy, z=z),
            Point(x=ox + width * res, y=oy, z=z),
            Point(x=ox + width * res, y=oy + height * res, z=z),
            Point(x=ox, y=oy + height * res, z=z),
            Point(x=ox, y=oy, z=z),
        ]
        boundary.points.extend(corners)
        boundary.colors.extend(
            [ColorRGBA(r=0.35, g=0.65, b=0.95, a=1.0) for _ in corners]
        )

        markers: list[Marker] = [boundary]
        if free.points:
            markers.append(free)
        if occupied.points:
            markers.append(occupied)
        if unknown.points and not has_known:
            markers.append(unknown)
        return markers

    @staticmethod
    def _empty_marker(msg: OccupancyGrid, namespace: str, marker_id: int, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = msg.header.frame_id or 'map'
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker


def main():
    rclpy.init()
    node = MapToMarkers()
    try:
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
