#!/usr/bin/env python3
"""HDMI map preview using matplotlib (CPU, no RViz GLSL)."""

import os
import sys

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapPreviewHdmi(Node):
    def __init__(self):
        super().__init__('map_preview_hdmi')
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        self.im = None
        self.ax.set_title('SLAM Map Preview (/map)')
        self.ax.set_xlabel('col')
        self.ax.set_ylabel('row')
        plt.ion()
        plt.show(block=False)
        self.get_logger().info('HDMI map preview started (matplotlib)')

    def _on_map(self, msg: OccupancyGrid):
        width = msg.info.width
        height = msg.info.height
        if width == 0 or height == 0:
            return
        grid = np.array(msg.data, dtype=np.int16).reshape((height, width))
        display = np.zeros((height, width, 3), dtype=np.float32)
        unknown = grid < 0
        free = grid == 0
        occupied = grid > 50
        display[unknown] = (0.12, 0.12, 0.12)
        display[free] = (0.78, 0.78, 0.78)
        display[occupied] = (0.0, 0.0, 0.0)
        if self.im is None:
            self.im = self.ax.imshow(display, origin='lower', interpolation='nearest')
        else:
            self.im.set_data(display)
        free_n = int(free.sum())
        occ_n = int(occupied.sum())
        self.ax.set_title(f'/map  free={free_n}  occupied={occ_n}  unknown={int(unknown.sum())}')
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def spin_with_ui(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            plt.pause(0.01)
            if not plt.fignum_exists(self.fig.number):
                break


def main():
    if not os.environ.get('DISPLAY'):
        print('ERROR: DISPLAY 未设置，无法打开 HDMI 窗口')
        sys.exit(1)
    rclpy.init()
    node = MapPreviewHdmi()
    try:
        node.spin_with_ui()
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        plt.close('all')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
