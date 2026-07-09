#!/usr/bin/env python3
"""Trapezoidal cmd_vel smoother for mapping teleop (keyboard step -> smooth motion)."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def ramp_toward(current: float, target: float, max_delta: float) -> float:
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)


class CmdVelSmoother(Node):
    def __init__(self) -> None:
        super().__init__('cmd_vel_smoother')

        self.declare_parameter('input_topic', 'cmd_vel_teleop')
        self.declare_parameter('output_topic', 'cmd_vel')
        self.declare_parameter('frequency', 30.0)
        self.declare_parameter('max_accel_v', 0.2)
        self.declare_parameter('max_accel_w', 0.5)
        self.declare_parameter('max_decel_v', 0.3)
        self.declare_parameter('max_decel_w', 0.6)
        self.declare_parameter('min_wz_out', 0.20)
        self.declare_parameter('turn_request_threshold', 0.01)
        self.declare_parameter('turn_snap_threshold', 0.08)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.freq = float(self.get_parameter('frequency').value)
        self.max_accel_v = float(self.get_parameter('max_accel_v').value)
        self.max_accel_w = float(self.get_parameter('max_accel_w').value)
        self.max_decel_v = float(self.get_parameter('max_decel_v').value)
        self.max_decel_w = float(self.get_parameter('max_decel_w').value)
        self.min_wz_out = float(self.get_parameter('min_wz_out').value)
        self.turn_threshold = float(self.get_parameter('turn_request_threshold').value)
        self.turn_snap_threshold = float(self.get_parameter('turn_snap_threshold').value)

        self.target_vx = 0.0
        self.target_wz = 0.0
        self.out_vx = 0.0
        self.out_wz = 0.0

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(Twist, in_topic, self._on_cmd, 10)
        self.create_timer(1.0 / self.freq, self._tick)

        self.get_logger().info(
            f'Smoothing {in_topic} -> {out_topic} at {self.freq:.0f} Hz '
            f'(min_wz_out={self.min_wz_out})'
        )

    def _on_cmd(self, msg: Twist) -> None:
        self.target_vx = msg.linear.x
        self.target_wz = msg.angular.z

    def _apply_stiction(self, target_wz: float, out_wz: float) -> float:
        if abs(target_wz) < self.turn_threshold:
            return out_wz
        if abs(out_wz) < self.min_wz_out:
            return math.copysign(self.min_wz_out, target_wz)
        return out_wz

    def _tick(self) -> None:
        dt = 1.0 / self.freq

        if abs(self.target_vx) >= abs(self.out_vx):
            max_dv = self.max_accel_v * dt
        else:
            max_dv = self.max_decel_v * dt

        if abs(self.target_wz) >= abs(self.out_wz):
            max_dw = self.max_accel_w * dt
        else:
            max_dw = self.max_decel_w * dt

        self.out_vx = ramp_toward(self.out_vx, self.target_vx, max_dv)

        if abs(self.target_wz) >= self.turn_snap_threshold:
            snapped = self.target_wz
            if abs(snapped) < self.min_wz_out:
                snapped = math.copysign(self.min_wz_out, snapped)
            self.out_wz = snapped
        else:
            self.out_wz = ramp_toward(self.out_wz, self.target_wz, max_dw)
            self.out_wz = self._apply_stiction(self.target_wz, self.out_wz)

        if abs(self.target_vx) < 1e-4 and abs(self.out_vx) < 1e-3:
            self.out_vx = 0.0
        if abs(self.target_wz) < self.turn_threshold and abs(self.out_wz) < 1e-3:
            self.out_wz = 0.0

        msg = Twist()
        msg.linear.x = self.out_vx
        msg.angular.z = self.out_wz
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = CmdVelSmoother()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
