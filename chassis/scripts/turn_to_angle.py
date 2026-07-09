#!/usr/bin/env python3
"""Closed-loop in-place turn to a target angle using odom_combined TF (SLAM frame)."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_delta(delta: float) -> float:
    return math.atan2(math.sin(delta), math.cos(delta))


class TurnToAngle(Node):
    def __init__(
        self,
        target_deg: float,
        wz: float,
        tol_deg: float,
        drift_sec: float,
        drift_tol_deg: float,
        settle_sec: float,
        rate_hz: float,
        timeout_sec: float,
    ) -> None:
        super().__init__('turn_to_angle')
        self.target_rad = math.radians(abs(target_deg))
        self.wz_cmd = wz if wz != 0.0 else (-0.15 if target_deg > 0 else 0.15)
        if target_deg < 0:
            self.wz_cmd = -abs(self.wz_cmd)
        elif target_deg > 0 and self.wz_cmd > 0:
            self.wz_cmd = -self.wz_cmd
        self.tol_rad = math.radians(tol_deg)
        self.drift_sec = drift_sec
        self.drift_tol_rad = math.radians(drift_tol_deg)
        self.settle_sec = settle_sec
        self.period = 1.0 / rate_hz
        self.timeout_sec = timeout_sec

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_yaw0: float | None = None
        self.odom_yaw_end = 0.0
        self.imu_yaw0: float | None = None
        self.imu_yaw_end = 0.0
        self.imu_integrated = 0.0
        self.last_imu_t: float | None = None
        self.fused_yaw0: float | None = None
        self.fused_yaw_end = 0.0
        self.yaw_at_stop: float | None = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Imu, '/imu_mapped', self._on_imu, 10)
        # Raw /imu for comparison only (unmapped ~35 deg per 90 deg physical turn)

        self.phase = 'wait_tf'
        self.start_mono = time.monotonic()
        self.stop_mono: float | None = None
        self.settle_mono: float | None = None
        self.done = False
        self.pass_turn = False
        self.pass_drift = False

        self.create_timer(self.period, self._control_step)

    def _lookup_fused_yaw(self) -> float | None:
        try:
            t = self.tf_buffer.lookup_transform(
                'odom_combined', 'base_footprint', rclpy.time.Time()
            )
            q = t.transform.rotation
            return yaw_from_quat(q.x, q.y, q.z, q.w)
        except Exception:
            return None

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if self.odom_yaw0 is None:
            self.odom_yaw0 = yaw
        self.odom_yaw_end = yaw

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if abs(q.w) > 1e-6 or abs(q.z) > 1e-6:
            yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
            if self.imu_yaw0 is None:
                self.imu_yaw0 = yaw
            self.imu_yaw_end = yaw
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_t is not None:
            dt = stamp - self.last_imu_t
            if 0.0 < dt < 0.5:
                self.imu_integrated += msg.angular_velocity.z * dt
        self.last_imu_t = stamp

    def _fused_delta(self) -> float | None:
        if self.fused_yaw0 is None:
            return None
        return normalize_delta(self.fused_yaw_end - self.fused_yaw0)

    def _control_step(self) -> None:
        if self.done:
            return

        elapsed = time.monotonic() - self.start_mono
        if elapsed > self.timeout_sec and self.phase != 'drift':
            self._stop_and_fail('TIMEOUT waiting for turn completion')
            return

        fused_yaw = self._lookup_fused_yaw()
        if fused_yaw is None:
            if self.phase == 'wait_tf' and elapsed > 15.0:
                self._stop_and_fail('TIMEOUT: odom_combined->base_footprint TF missing (start T1b)')
            return

        if self.fused_yaw0 is None:
            self.fused_yaw0 = fused_yaw
            self.get_logger().info(f'yaw0={math.degrees(fused_yaw):.2f} deg')
            self.phase = 'turn'

        self.fused_yaw_end = fused_yaw
        delta = abs(self._fused_delta() or 0.0)

        twist = Twist()
        if self.phase == 'turn':
            if delta >= self.target_rad - self.tol_rad:
                twist.angular.z = 0.0
                self.cmd_pub.publish(Twist())
                self.yaw_at_stop = fused_yaw
                self.phase = 'settle'
                self.settle_mono = time.monotonic()
                self.get_logger().info(
                    f'target reached: delta={math.degrees(delta):.2f} deg'
                )
            else:
                twist.angular.z = self.wz_cmd
                self.cmd_pub.publish(twist)
        elif self.phase == 'settle':
            self.cmd_pub.publish(Twist())
            if time.monotonic() - (self.settle_mono or time.monotonic()) >= self.settle_sec:
                if self.drift_sec <= 0.0:
                    self._report()
                    return
                self.phase = 'drift'
                self.stop_mono = time.monotonic()
        elif self.phase == 'drift':
            self.cmd_pub.publish(Twist())
            if time.monotonic() - (self.stop_mono or time.monotonic()) >= self.drift_sec:
                self._report()

    def _stop_and_fail(self, reason: str) -> None:
        self.cmd_pub.publish(Twist())
        print(f'FAIL: {reason}')
        self.done = True

    def _delta(self, start: float | None, end: float) -> float | None:
        if start is None:
            return None
        return normalize_delta(end - start)

    def _report(self) -> None:
        if self.done:
            return
        self.done = True
        self.cmd_pub.publish(Twist())

        report_yaw = self.yaw_at_stop if self.yaw_at_stop is not None else self.fused_yaw_end
        fused_delta = None
        if self.fused_yaw0 is not None:
            fused_delta = normalize_delta(report_yaw - self.fused_yaw0)
        odom_delta = self._delta(self.odom_yaw0, self.odom_yaw_end)
        imu_delta = self._delta(self.imu_yaw0, self.imu_yaw_end)

        print('=== Closed-loop turn calibration ===')
        print(f'  cmd angular.z={self.wz_cmd:.3f} rad/s  target={math.degrees(self.target_rad):.1f} deg')
        if self.fused_yaw0 is not None:
            print(f'  fused yaw0           {math.degrees(self.fused_yaw0):+.2f} deg')
            print(f'  fused yaw@stop       {math.degrees(report_yaw):+.2f} deg')
        if fused_delta is not None:
            print(f'  fused Δyaw (SLAM TF) {math.degrees(fused_delta):+.2f} deg')
        if odom_delta is not None:
            print(f'  wheel odom Δyaw      {math.degrees(odom_delta):+.2f} deg')
        if imu_delta is not None:
            print(f'  IMU mapped Δyaw       {math.degrees(imu_delta):+.2f} deg')
        elif abs(self.imu_integrated) > 0.01:
            print(f'  IMU mapped gz integ.  {math.degrees(self.imu_integrated):+.2f} deg')

        if fused_delta is not None:
            err = abs(abs(fused_delta) - self.target_rad)
            self.pass_turn = err <= math.radians(10.0)
            lo = math.radians(80.0)
            hi = math.radians(100.0)
            in_band = lo <= abs(fused_delta) <= hi
            print(f'  |Δyaw - target|      {math.degrees(err):.2f} deg')
            if in_band and self.pass_turn:
                print('  turn accuracy: PASS (80-100 deg band, error <= 10 deg)')
            else:
                print('  turn accuracy: FAIL (adjust --wz or check slip/IMU)')

        if self.yaw_at_stop is not None:
            y_end = self._lookup_fused_yaw()
            if y_end is not None:
                drift = abs(normalize_delta(y_end - self.yaw_at_stop))
                self.pass_drift = drift <= self.drift_tol_rad
                print(f'  post-stop drift ({self.drift_sec:.0f}s) {math.degrees(drift):.3f} deg')
                if self.pass_drift:
                    print('  post-stop drift: PASS')
                else:
                    print('  post-stop drift: FAIL')

        if fused_delta is not None and self.pass_turn and self.pass_drift:
            print('')
            print('RESULT: PASS — safe to use this wz for mapping teleop tuning.')
            sys.exit(0)
        print('')
        print('RESULT: FAIL — do not scan map until turn calibration PASS.')
        sys.exit(1)


def main() -> None:
    parser = argparse.ArgumentParser(description='Closed-loop turn to target angle')
    parser.add_argument('--angle', type=float, default=90.0, help='Target turn magnitude (deg, CW default)')
    parser.add_argument('--wz', type=float, default=-0.15, help='angular.z cmd (rad/s, negative=CW)')
    parser.add_argument('--tol', type=float, default=2.0, help='Stop tolerance (deg)')
    parser.add_argument('--drift-sec', type=float, default=5.0, help='Post-stop drift check duration')
    parser.add_argument('--drift-tol', type=float, default=0.2, help='Max post-stop drift (deg)')
    parser.add_argument('--settle-sec', type=float, default=2.0, help='Wait after stop before drift check')
    parser.add_argument('--rate', type=float, default=20.0, help='cmd_vel publish rate (Hz)')
    parser.add_argument('--timeout', type=float, default=60.0, help='Max turn time (s)')
    args = parser.parse_args()

    rclpy.init()
    node = TurnToAngle(
        target_deg=args.angle,
        wz=args.wz,
        tol_deg=args.tol,
        drift_sec=args.drift_sec,
        drift_tol_deg=args.drift_tol,
        settle_sec=args.settle_sec,
        rate_hz=args.rate,
        timeout_sec=args.timeout,
    )
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
        print('Aborted.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
