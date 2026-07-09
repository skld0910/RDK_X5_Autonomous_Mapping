#!/usr/bin/env python3
"""Wait until map -> laser TF is available (for SLAM startup)."""

import sys
import time

import rclpy
from tf2_ros import Buffer, TransformListener


def main():
    timeout_sec = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    node = rclpy.create_node('wait_for_map_tf')
    buffer = Buffer()
    TransformListener(buffer, node)
    deadline = time.time() + timeout_sec
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            buffer.lookup_transform('map', 'laser', rclpy.time.Time())
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            sys.exit(0)
        except Exception:
            time.sleep(0.5)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(1)


if __name__ == '__main__':
    main()
