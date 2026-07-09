#!/usr/bin/env python3
"""Odom+IMU fusion fallback: wheel x,y + IMU yaw (bias-corrected, ZARU when stationary).

Requires chassis with publish_tf:=false. Prefer robot_localization EKF when available.
Subscribes /imu_corrected if present, else /imu with internal bias estimate.
"""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class OdomImuFusion(Node):
    def __init__(self) -> None:
        super().__init__('odom_imu_fusion')
        self.declare_parameter('odom_frame', 'odom_combined')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_hz', 50.0)
        self.declare_parameter('imu_topic', 'imu')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        publish_hz = float(self.get_parameter('publish_hz').value)
        imu_topic = self.get_parameter('imu_topic').value

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_imu_t: float | None = None
        self.have_odom = False
        self.have_imu = False
        self.initialized = False
        self.use_corrected_imu = False
        self.gz_bias = 0.0
        self.calibration_gz: list[float] = []
        self.stationary_since: float | None = None
        self.last_wheel_v = 0.0
        self.last_cmd_wz = 0.0

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom_combined', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_cmd_teleop, 10)
        self.create_subscription(Imu, imu_topic, self._on_imu, 10)
        if imu_topic != 'imu':
            self.create_subscription(Imu, 'imu', self._on_imu_raw_fallback, 10)
        self.create_timer(1.0 / publish_hz, self._publish_timer)
        self.get_logger().info(
            f'Fusion: wheel x,y + IMU gz -> /odom_combined '
            f'TF {self.odom_frame}->{self.base_frame} @ {publish_hz:.0f} Hz '
            f'(imu={imu_topic})'
        )

    def _on_cmd(self, msg: Twist) -> None:
        self.last_cmd_wz = abs(msg.angular.z)

    def _on_cmd_teleop(self, msg: Twist) -> None:
        self.last_cmd_wz = min(self.last_cmd_wz, abs(msg.angular.z))

    def _is_stationary(self) -> bool:
        if self.last_wheel_v > 0.02:
            return False
        return self.last_cmd_wz < 0.01

    def _on_imu_raw_fallback(self, msg: Imu) -> None:
        if self.use_corrected_imu:
            return
        self._integrate_imu(msg, apply_internal_bias=True)

    def _on_imu(self, msg: Imu) -> None:
        self.use_corrected_imu = True
        self._integrate_imu(msg, apply_internal_bias=False)

    def _integrate_imu(self, msg: Imu, apply_internal_bias: bool) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gz = msg.angular_velocity.z
        if apply_internal_bias:
            if self._is_stationary() and len(self.calibration_gz) < 80:
                self.calibration_gz.append(gz)
                if len(self.calibration_gz) >= 80:
                    self.gz_bias = sum(self.calibration_gz) / len(self.calibration_gz)
                    self.get_logger().info(f'Internal gz_bias={self.gz_bias:.6f} rad/s')
            gz -= self.gz_bias

        now = time.monotonic()
        if self._is_stationary():
            if self.stationary_since is None:
                self.stationary_since = now
            elif (now - self.stationary_since) >= 0.5:
                self.last_imu_t = t
                self.have_imu = True
                if not self.initialized and self.have_odom:
                    self.initialized = True
                return
        else:
            self.stationary_since = None

        if self.last_imu_t is not None:
            dt = t - self.last_imu_t
            if 0.0 < dt < 0.5:
                self.yaw += gz * dt
                self.have_imu = True
        elif self.have_odom:
            q = msg.orientation
            if abs(q.w) > 1e-6:
                self.yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
                self.have_imu = True

        self.last_imu_t = t
        if not self.initialized and self.have_odom and self.have_imu:
            self.initialized = True

    def _on_odom(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.last_wheel_v = math.hypot(vx, vy)
        self.have_odom = True
        if not self.initialized and not self.have_imu:
            self.yaw = yaw_from_quat(
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
            )

    def _publish_timer(self) -> None:
        if not self.initialized:
            return
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = quat_from_yaw(self.yaw)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        self.odom_pub.publish(out)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)


def main() -> None:
    rclpy.init()
    node = OdomImuFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
