#!/usr/bin/env python3
"""Report /map exploration progress and /map_markers health for handheld SLAM."""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker


class MapStatusChecker(Node):
    def __init__(self, wait_sec: float):
        super().__init__('check_map_status')
        self._wait_sec = wait_sec
        self._map: OccupancyGrid | None = None
        self._marker_count = 0
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(Marker, '/map_markers', self._on_marker, 10)

    def _on_map(self, msg: OccupancyGrid):
        self._map = msg

    def _on_marker(self, msg: Marker):
        self._marker_count += 1

    def run(self) -> int:
        deadline = time.time() + self._wait_sec
        while time.time() < deadline and self._map is None:
            rclpy.spin_once(self, timeout_sec=0.2)

        if self._map is None:
            print('FAIL: 未收到 /map，请确认 slam_toolbox 已启动')
            return 1

        msg = self._map
        free = occupied = unknown = 0
        for value in msg.data:
            if value == 0:
                free += 1
            elif value > 50:
                occupied += 1
            else:
                unknown += 1

        width = msg.info.width
        height = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        print('=== SLAM 地图状态 ===')
        print(f'尺寸: {width} x {height}  ({width * res:.2f} m x {height * res:.2f} m)')
        print(f'原点: ({ox:.2f}, {oy:.2f})  分辨率: {res:.3f} m')
        print(f'自由(0): {free}  障碍(>50): {occupied}  未知(-1): {unknown}')
        print(f'/map_markers 消息数: {self._marker_count}')

        if free + occupied == 0:
            print('')
            print('提示: 地图尚未探索。请沿墙缓慢平移 30–60 秒后再检查。')
            print('  - 每走 0.3–0.5 m 停 2–3 秒')
            print('  - 约 70% 平移 + 30% 缓慢转向')
            return 1

        print('')
        print('OK: 地图已有探索数据，可在 RViz MapMarkers 看到灰黑区域。')
        print('保存: ros2 run nav2_map_server map_saver_cli -f /root/workspace/maps/my_room')
        return 0


def main():
    wait_sec = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    rclpy.init()
    node = MapStatusChecker(wait_sec)
    try:
        code = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
