#!/usr/bin/env python3
"""Scale IMU yaw/angular_velocity.z to match physical rotation (90° ↔ ~35° raw).

Subscribes /imu (default), publishes /imu_mapped with:
  - orientation yaw delta scaled by yaw_scale from first sample reference
  - angular_velocity.z scaled by yaw_scale
  - orientation_covariance[8] scaled by yaw_scale^2

Does not modify the driver or Mahony output on /imu.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def normalize_delta(delta: float) -> float:
    return math.atan2(math.sin(delta), math.cos(delta))


class ImuYawMapper(Node):
    def __init__(self) -> None:
        super().__init__('imu_yaw_mapper')
        self.declare_parameter('input_topic', 'imu')
        self.declare_parameter('output_topic', 'imu_mapped')
        self.declare_parameter('yaw_scale', 2.5714285714)
        self.declare_parameter('yaw_offset_deg', 0.0)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.yaw_scale = float(self.get_parameter('yaw_scale').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        self.yaw_ref: float | None = None

        self.pub = self.create_publisher(Imu, out_topic, 10)
        self.create_subscription(Imu, in_topic, self._on_imu, 10)

        self.get_logger().info(
            f'IMU yaw mapper: {in_topic} -> {out_topic} '
            f'(yaw_scale={self.yaw_scale:.6f}, offset={math.degrees(self.yaw_offset):.1f} deg)'
        )

    def _map_yaw(self, raw_yaw: float) -> float:
        if self.yaw_ref is None:
            self.yaw_ref = raw_yaw
            self.get_logger().info(
                f'yaw reference locked: {math.degrees(raw_yaw):.2f} deg '
                f'(mapped yaw at lock = {math.degrees(self.yaw_offset):.1f} deg)'
            )
        delta = normalize_delta(raw_yaw - self.yaw_ref)
        # offset = absolute odom yaw when car is in lock pose (delta=0); do not add yaw_ref
        return normalize_delta(delta * self.yaw_scale + self.yaw_offset)

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        raw_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        mapped_yaw = self._map_yaw(raw_yaw)
        mx, my, mz, mw = quat_from_yaw(mapped_yaw)

        out = Imu()
        out.header = msg.header
        out.orientation.x = mx
        out.orientation.y = my
        out.orientation.z = mz
        out.orientation.w = mw

        out.orientation_covariance = list(msg.orientation_covariance)
        if len(out.orientation_covariance) >= 9:
            scale_sq = self.yaw_scale * self.yaw_scale
            out.orientation_covariance[8] = msg.orientation_covariance[8] * scale_sq

        out.angular_velocity = msg.angular_velocity
        out.angular_velocity.z = msg.angular_velocity.z * self.yaw_scale
        out.angular_velocity_covariance = list(msg.angular_velocity_covariance)
        if len(out.angular_velocity_covariance) >= 9:
            scale_sq = self.yaw_scale * self.yaw_scale
            out.angular_velocity_covariance[8] = (
                msg.angular_velocity_covariance[8] * scale_sq
            )

        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ImuYawMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
