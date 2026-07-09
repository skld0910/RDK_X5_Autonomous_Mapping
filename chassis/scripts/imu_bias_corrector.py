#!/usr/bin/env python3
"""IMU gyro bias correction + stationary ZARU for mapping fusion.

Subscribes /imu, publishes /imu_corrected with:
  - startup stationary bias estimate (gz mean)
  - angular_velocity.z -= gz_bias
  - when robot is stationary: force vyaw=0 (ZARU)
  - reasonable angular_velocity covariance (avoids EKF over-trusting raw IMU)

Requires T1 chassis for wheel velocity stationary detection.
"""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuBiasCorrector(Node):
    def __init__(self) -> None:
        super().__init__('imu_bias_corrector')
        self.declare_parameter('input_topic', 'imu')
        self.declare_parameter('output_topic', 'imu_corrected')
        self.declare_parameter('calibration_samples', 80)
        self.declare_parameter('stationary_wheel_v_thresh', 0.02)
        self.declare_parameter('stationary_gz_thresh', 0.08)
        self.declare_parameter('stationary_duration_sec', 0.5)
        self.declare_parameter('cmd_vel_stationary_thresh', 0.01)
        self.declare_parameter('vyaw_std', 0.025)

        self.calibration_samples = int(self.get_parameter('calibration_samples').value)
        self.wheel_v_thresh = float(self.get_parameter('stationary_wheel_v_thresh').value)
        self.stationary_gz_thresh = float(self.get_parameter('stationary_gz_thresh').value)
        self.stationary_duration = float(self.get_parameter('stationary_duration_sec').value)
        self.cmd_thresh = float(self.get_parameter('cmd_vel_stationary_thresh').value)
        vyaw_std = float(self.get_parameter('vyaw_std').value)
        self.vyaw_var = vyaw_std * vyaw_std

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value

        self.gz_bias = 0.0
        self.calibrated = False
        self.calibration_gz: list[float] = []
        self.stationary_since: float | None = None
        self.last_wheel_v = 0.0
        self.last_cmd_wz = 0.0
        self.got_odom = False

        self.pub = self.create_publisher(Imu, out_topic, 10)
        self.create_subscription(Imu, in_topic, self._on_imu, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_cmd_teleop, 10)

        self.get_logger().info(
            f'IMU bias corrector: {in_topic} -> {out_topic} '
            f'(cal_samples={self.calibration_samples})'
        )

    def _on_odom(self, msg: Odometry) -> None:
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.last_wheel_v = math.hypot(vx, vy)
        self.got_odom = True

    def _on_cmd(self, msg: Twist) -> None:
        self.last_cmd_wz = abs(msg.angular.z)

    def _on_cmd_teleop(self, msg: Twist) -> None:
        self.last_cmd_wz = min(self.last_cmd_wz, abs(msg.angular.z))

    def _is_stationary(self) -> bool:
        if not self.got_odom:
            return False
        if self.last_wheel_v > self.wheel_v_thresh:
            return False
        return self.last_cmd_wz < self.cmd_thresh

    def _update_stationary(self, now: float) -> bool:
        if self._is_stationary():
            if self.stationary_since is None:
                self.stationary_since = now
            return (now - self.stationary_since) >= self.stationary_duration
        self.stationary_since = None
        return False

    def _calibrate_bias(self, gz_raw: float) -> None:
        if self.calibrated:
            return
        if not self._is_stationary():
            return
        self.calibration_gz.append(gz_raw)
        if len(self.calibration_gz) >= self.calibration_samples:
            self.gz_bias = sum(self.calibration_gz) / len(self.calibration_gz)
            self.calibrated = True
            self.get_logger().info(
                f'Gyros bias calibrated: gz_bias={self.gz_bias:.6f} rad/s '
                f'({math.degrees(self.gz_bias):.3f} deg/s) from '
                f'{len(self.calibration_gz)} samples'
            )

    def _on_imu(self, msg: Imu) -> None:
        now = time.monotonic()
        gz_raw = msg.angular_velocity.z

        if not self.calibrated:
            self._calibrate_bias(gz_raw)
            out = Imu()
            out.header = msg.header
            out.orientation = msg.orientation
            out.orientation_covariance = list(msg.orientation_covariance)
            out.angular_velocity = msg.angular_velocity
            out.angular_velocity_covariance = list(msg.angular_velocity_covariance)
            if len(out.angular_velocity_covariance) >= 9:
                out.angular_velocity_covariance[8] = max(
                    out.angular_velocity_covariance[8], self.vyaw_var * 4.0
                )
            out.linear_acceleration = msg.linear_acceleration
            out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)
            self.pub.publish(out)
            return

        stationary = self._update_stationary(now)
        gz = 0.0 if stationary else (gz_raw - self.gz_bias)

        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = list(msg.orientation_covariance)
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity.z = gz
        out.angular_velocity_covariance = list(msg.angular_velocity_covariance)
        if out.angular_velocity_covariance[8] < self.vyaw_var:
            out.angular_velocity_covariance[8] = self.vyaw_var
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ImuBiasCorrector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
