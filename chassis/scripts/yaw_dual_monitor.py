#!/usr/bin/env python3
"""Simple mapped yaw monitor for SLAM: physical rotation + RViz TF cumulative angles."""

from __future__ import annotations

import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_delta(delta: float) -> float:
    return math.atan2(math.sin(delta), math.cos(delta))


def cum_to_heading_0_360(cumulative_rad: float) -> float:
    """Heading relative to --zero start, wrapped to [0, 360)."""
    deg = math.degrees(cumulative_rad) % 360.0
    if deg < 0.0:
        deg += 360.0
    return deg


def yaw_to_heading_0_360(yaw_rad: float) -> float:
    """Absolute yaw in odom/IMU frame, wrapped to [0, 360) — matches RViz RPY sense."""
    deg = math.degrees(yaw_rad) % 360.0
    if deg < 0.0:
        deg += 360.0
    return deg


class CumulativeTracker:
    def __init__(self) -> None:
        self.last_yaw: float | None = None
        self.cumulative_rad = 0.0

    def reset(self) -> None:
        self.last_yaw = None
        self.cumulative_rad = 0.0

    def update(self, yaw: float) -> None:
        if self.last_yaw is None:
            self.last_yaw = yaw
            return
        self.cumulative_rad += normalize_delta(yaw - self.last_yaw)
        self.last_yaw = yaw


class YawDualMonitor(Node):
    def __init__(
        self,
        raw_topic: str,
        mapped_topic: str,
        yaw_scale: float,
        with_tf: bool,
        rate_hz: float,
        zero_on_start: bool,
        verbose: bool,
    ) -> None:
        super().__init__('yaw_dual_monitor')
        self.yaw_scale = yaw_scale
        self.with_tf = with_tf
        self.verbose = verbose
        self.period = 1.0 / rate_hz

        self.raw_yaw: float | None = None
        self.mapped_yaw: float | None = None
        self.got_mapped_topic = False
        self.yaw_ref: float | None = None
        self.computed_mapped_yaw: float | None = None
        self.tf_yaw: float | None = None

        self.mapped_tracker = CumulativeTracker()
        self.tf_tracker = CumulativeTracker()

        self._pending_zero = zero_on_start
        self._zeroed = False
        self._line_width = 0

        self.tf_buffer: Buffer | None = None
        self.tf_listener: TransformListener | None = None
        if with_tf:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Imu, raw_topic, self._on_raw_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, mapped_topic, self._on_mapped_imu, qos_profile_sensor_data
        )
        self.create_timer(self.period, self._render)

    def _map_yaw(self, raw_yaw: float) -> float:
        if self.yaw_ref is None:
            self.yaw_ref = raw_yaw
            return raw_yaw
        delta = normalize_delta(raw_yaw - self.yaw_ref)
        return self.yaw_ref + delta * self.yaw_scale

    def _reset_zero(self) -> None:
        self.yaw_ref = self.raw_yaw
        self.mapped_tracker.reset()
        self.tf_tracker.reset()
        mapped = self._current_mapped_yaw()
        if mapped is not None:
            self.mapped_tracker.update(mapped)
        if self.tf_yaw is not None:
            self.tf_tracker.update(self.tf_yaw)
        self._zeroed = True
        self._pending_zero = False

    def _current_mapped_yaw(self) -> float | None:
        if self.got_mapped_topic and self.mapped_yaw is not None:
            return self.mapped_yaw
        return self.computed_mapped_yaw

    def _on_raw_imu(self, msg: Imu) -> None:
        q = msg.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        self.raw_yaw = yaw
        self.computed_mapped_yaw = self._map_yaw(yaw)

        if self._pending_zero and not self._zeroed:
            self._reset_zero()
            return

        mapped = self._current_mapped_yaw()
        if mapped is not None:
            self.mapped_tracker.update(mapped)

    def _on_mapped_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.mapped_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        self.got_mapped_topic = True

    def _lookup_tf_yaw(self) -> float | None:
        if self.tf_buffer is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                'odom_combined', 'base_footprint', Time()
            )
            q = t.transform.rotation
            yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
            self.tf_yaw = yaw
            self.tf_tracker.update(yaw)
            return yaw
        except Exception:
            return None

    def _write_line(self, text: str) -> None:
        pad = max(self._line_width - len(text), 0)
        sys.stdout.write('\r' + text + ' ' * pad)
        sys.stdout.flush()
        self._line_width = max(self._line_width, len(text))

    def _fmt_mapped(self, mapped_cum: float) -> str:
        heading = cum_to_heading_0_360(self.mapped_tracker.cumulative_rad)
        return f'映射 朝向{heading:6.2f}°(累计{mapped_cum:+7.2f}°)'

    def _fmt_tf(self, tf_cum: float) -> str:
        heading = yaw_to_heading_0_360(self.tf_yaw) if self.tf_yaw is not None else 0.0
        return f'RViz 朝向{heading:6.2f}°(累计{tf_cum:+7.2f}°)'

    def _render(self) -> None:
        if self.with_tf:
            self._lookup_tf_yaw()

        mapped_cum = math.degrees(self.mapped_tracker.cumulative_rad)
        if self._current_mapped_yaw() is None:
            line = '等待 IMU 数据...'
        elif self.with_tf:
            if self.tf_yaw is None:
                line = (
                    f'{self._fmt_mapped(mapped_cum)}   |   '
                    f'RViz: (等待 TF，需 T1b-map)'
                )
            else:
                tf_cum = math.degrees(self.tf_tracker.cumulative_rad)
                line = f'{self._fmt_mapped(mapped_cum)}   |   {self._fmt_tf(tf_cum)}'
        else:
            line = self._fmt_mapped(mapped_cum)

        if self.verbose:
            tag = 'topic' if self.got_mapped_topic else 'computed'
            line += f'   [mapper={tag}]'

        self._write_line(line)


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Simple mapped yaw monitor for SLAM mapping'
    )
    parser.add_argument('--raw-topic', default='imu', help='Raw IMU topic')
    parser.add_argument('--mapped-topic', default='imu_mapped', help='Mapped IMU topic')
    parser.add_argument(
        '--yaw-scale',
        type=float,
        default=2.5714285714,
        help='Scale when mapper offline (computed fallback)',
    )
    parser.add_argument(
        '--with-tf',
        action='store_true',
        help='Show RViz/SLAM TF cumulative angle',
    )
    parser.add_argument(
        '--zero',
        action='store_true',
        help='Reset cumulative to 0 at start (robot must be still)',
    )
    parser.add_argument(
        '--verbose',
        action='store_true',
        help='Append mapper status tag',
    )
    parser.add_argument('--rate', type=float, default=5.0, help='Refresh rate (Hz)')
    args = parser.parse_args()

    rclpy.init()
    node = YawDualMonitor(
        raw_topic=args.raw_topic,
        mapped_topic=args.mapped_topic,
        yaw_scale=args.yaw_scale,
        with_tf=args.with_tf,
        rate_hz=args.rate,
        zero_on_start=args.zero,
        verbose=args.verbose,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write('\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
