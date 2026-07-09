#!/usr/bin/env python3
"""Minimal YDLIDAR X3 single-channel parser for 24-byte { ... } packets."""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial


HEADER = 0x7B
FOOTER = 0x7D
PACKET_SIZE = 24


def parse_point(packet: bytes):
    if len(packet) != PACKET_SIZE or packet[0] != HEADER or packet[-1] != FOOTER:
        return None

    dist_raw = packet[11] | (packet[12] << 8)
    if dist_raw == 0:
        return None

    angle_deg = float(packet[9]) * 360.0 / 256.0
    if angle_deg >= 360.0:
        angle_deg -= 360.0

    dist_m = (dist_raw / 4.0) / 1000.0
    if dist_m < 0.05 or dist_m > 12.0:
        return None
    return angle_deg, dist_m


class X3ScanNode(Node):
    def __init__(self):
        super().__init__('ydlidar_x3_scan_node')
        self.declare_parameter('port', '/dev/ydlidar')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'laser_frame')
        self.declare_parameter('range_min', 0.1)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('min_points', 8)
        self.declare_parameter('publish_period', 0.33)
        self.declare_parameter('clear_every_n', 3)

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.min_points = int(self.get_parameter('min_points').value)
        publish_period = float(self.get_parameter('publish_period').value)
        self.clear_every_n = int(self.get_parameter('clear_every_n').value)

        self.pub = self.create_publisher(LaserScan, 'scan', 10)
        self.serial = serial.Serial(port, baud, timeout=0.05)
        self.serial.dtr = True
        self.serial.reset_input_buffer()

        self.buffer = bytearray()
        self.bins = {}
        self.bin_count = 720
        self.lock = threading.Lock()
        self.running = True
        self.scan_count = 0
        self._publish_attempts = 0

        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()
        self.timer = self.create_timer(publish_period, self._publish_scan)
        self.get_logger().info(
            f'X3 bridge started on {port} @ {baud} '
            f'(publish_period={publish_period}s, min_points={self.min_points})'
        )

    def _read_loop(self):
        while self.running and rclpy.ok():
            try:
                if not self.serial or not self.serial.is_open:
                    break
                chunk = self.serial.read(512)
            except (serial.SerialException, TypeError, OSError):
                if self.running:
                    time.sleep(0.1)
                break
            if not chunk:
                continue
            self.buffer.extend(chunk)
            while len(self.buffer) >= PACKET_SIZE:
                start = self.buffer.find(bytes([HEADER]))
                if start < 0:
                    self.buffer.clear()
                    break
                if start > 0:
                    del self.buffer[:start]
                if len(self.buffer) < PACKET_SIZE:
                    break
                packet = bytes(self.buffer[:PACKET_SIZE])
                del self.buffer[:PACKET_SIZE]
                if packet[-1] != FOOTER:
                    continue
                parsed = parse_point(packet)
                if parsed is None:
                    continue
                angle_deg, dist_m = parsed
                with self.lock:
                    idx = int(round(angle_deg / 360.0 * self.bin_count)) % self.bin_count
                    self.bins[idx] = dist_m

    def _publish_scan(self):
        with self.lock:
            point_count = len(self.bins)
            if point_count < self.min_points:
                return
            items = sorted(self.bins.items())
            self._publish_attempts += 1
            if self._publish_attempts >= self.clear_every_n:
                self.bins.clear()
                self._publish_attempts = 0

        angle_min = -math.pi
        angle_max = math.pi
        increment = 2.0 * math.pi / self.bin_count
        ranges = [float('inf')] * self.bin_count
        valid = 0
        for idx, dist_m in items:
            if 0 <= idx < self.bin_count:
                ranges[idx] = dist_m
                valid += 1

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = increment
        msg.time_increment = 0.0
        msg.scan_time = float(self.get_parameter('publish_period').value)
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges
        msg.intensities = []
        self.pub.publish(msg)
        self.scan_count += 1
        if self.scan_count <= 5 or self.scan_count % 20 == 0:
            self.get_logger().info(f'Published /scan #{self.scan_count}: {valid} valid points')

    def destroy_node(self):
        self.running = False
        if self.reader.is_alive():
            self.reader.join(timeout=1.0)
        if self.serial and self.serial.is_open:
            self.serial.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = X3ScanNode()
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
