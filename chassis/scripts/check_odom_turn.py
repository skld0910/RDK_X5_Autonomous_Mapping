#!/usr/bin/env python3
"""Compare wheel odom yaw vs mapped IMU yaw vs fused TF during in-place rotation."""

from __future__ import annotations

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class TurnSlipCheck(Node):
    def __init__(self, wz: float, duration: float) -> None:
        super().__init__('check_odom_turn')
        self.wz_cmd = wz
        self.duration = duration
        self.odom_yaw0: float | None = None
        self.imu_yaw0: float | None = None
        self.fused_yaw0: float | None = None
        self.odom_yaw_end = 0.0
        self.imu_yaw_end = 0.0
        self.fused_yaw_end = 0.0
        self.have_fused = False
        self.last_imu_t: float | None = None
        self.imu_integrated = 0.0

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Imu, '/imu_mapped', self._on_imu, 10)
        self.create_subscription(Odometry, '/odom_combined', self._on_fused, 10)
        cmd_topic = 'cmd_vel_teleop' if self._smoother_running() else 'cmd_vel'
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.get_logger().info(f'Publishing turn cmd on /{cmd_topic}')
        self.create_timer(0.05, self._publish_cmd)
        self.start = time.monotonic()
        self.stop_sent = False
        self.done = False

    def _smoother_running(self) -> bool:
        import subprocess

        try:
            return subprocess.run(
                ['pgrep', '-f', 'cmd_vel_smoother.py'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            ).returncode == 0
        except Exception:
            return False

    def _on_fused(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if self.fused_yaw0 is None:
            self.fused_yaw0 = yaw
        self.fused_yaw_end = yaw
        self.have_fused = True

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
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_t is not None:
            dt = t - self.last_imu_t
            if 0.0 < dt < 0.5:
                self.imu_integrated += msg.angular_velocity.z * dt
        self.last_imu_t = t

    def _publish_cmd(self) -> None:
        elapsed = time.monotonic() - self.start
        twist = Twist()
        if elapsed < self.duration:
            twist.angular.z = self.wz_cmd
            self.cmd_pub.publish(twist)
        elif not self.stop_sent:
            self.cmd_pub.publish(Twist())
            self.stop_sent = True
            self._finish_timer = self.create_timer(0.5, self._report_once)

    def _delta(self, start: float | None, end: float) -> float | None:
        if start is None:
            return None
        d = end - start
        return math.atan2(math.sin(d), math.cos(d))

    def _report_once(self) -> None:
        if getattr(self, '_reported', False):
            return
        self._reported = True
        self._finish_timer.cancel()
        if self.odom_yaw0 is None:
            print('FAIL: no /odom received')
            self.done = True
            return

        odom_delta = self._delta(self.odom_yaw0, self.odom_yaw_end)
        imu_delta = self._delta(self.imu_yaw0, self.imu_yaw_end)
        fused_delta = self._delta(self.fused_yaw0, self.fused_yaw_end)
        expected = self.wz_cmd * self.duration

        print('=== Turn slip check ===')
        print(f'  cmd angular.z={self.wz_cmd:.3f} rad/s  duration={self.duration:.1f}s')
        print(f'  expected (no slip)     ~{math.degrees(expected):+.1f}°')
        if odom_delta is not None:
            print(f'  wheel odom yaw change  {math.degrees(odom_delta):+.1f}°')
        if imu_delta is not None:
            print(f'  IMU mapped yaw change  {math.degrees(imu_delta):+.1f}°')
        elif abs(self.imu_integrated) > 0.05:
            print(f'  IMU mapped gz integ.   {math.degrees(self.imu_integrated):+.1f}°')
        if fused_delta is not None:
            print(f'  fused TF yaw change    {math.degrees(fused_delta):+.1f}°  (SLAM uses this)')
        else:
            print('  fused TF yaw change    N/A — start T1a-map + T1b-map (run_odom_fusion_mapped.sh)')

        ref = (
            self.imu_integrated
            if abs(self.imu_integrated) > abs(imu_delta or 0.0)
            else (imu_delta if imu_delta is not None else self.imu_integrated)
        )
        if fused_delta is not None and odom_delta is not None:
            fused_gap = abs(fused_delta - ref)
            wheel_gap = abs(odom_delta - ref)
            print(f'  fused vs mapped gap    {math.degrees(fused_delta - ref):+.1f}°')
            if fused_gap < wheel_gap * 0.5:
                print('')
                print('RESULT: PASS — fused TF tracks mapped IMU better than wheel odom.')
            elif fused_gap < wheel_gap:
                print('')
                print('RESULT: OK — fused TF closer to mapped IMU than raw wheel odom.')
            elif fused_gap < 0.1:
                print('')
                print('RESULT: PASS — fused heading tracks mapped IMU (low motion).')
            else:
                print('')
                print('RESULT: WARN — fused TF not aligned with /imu_mapped; check T1a-map + T1b-map.')
        elif abs(ref) > 0.05 and odom_delta is not None:
            slip_pct = (odom_delta - ref) / ref * 100.0
            print(f'  wheel vs mapped gap    {math.degrees(odom_delta - ref):+.1f}°  ({slip_pct:+.0f}%)')
            if fused_delta is not None:
                fused_gap = abs(fused_delta - ref)
                wheel_gap = abs(odom_delta - ref)
                print(f'  fused vs mapped gap    {math.degrees(fused_delta - ref):+.1f}°')
                if fused_gap < wheel_gap * 0.5:
                    print('')
                    print('RESULT: PASS — fused TF tracks mapped IMU better than wheel odom.')
                elif fused_gap < wheel_gap:
                    print('')
                    print('RESULT: OK — fused TF closer to mapped IMU than raw wheel odom.')
                else:
                    print('')
                    print('RESULT: WARN — fused TF not aligned; check T1a-map + T1b-map.')
            elif abs(odom_delta) > abs(ref) * 1.15:
                print('')
                print('RESULT: SLIP — wheel odom over-reports. Start T1a-map + T1b-map.')
            else:
                print('')
                print('RESULT: wheel odom reasonably matches mapped IMU.')
        else:
            print('WARN: insufficient /imu_mapped data — check T1a-map and Motor enable.')
        self.done = True


def main() -> None:
    wz = float(sys.argv[1]) if len(sys.argv) > 1 else 0.22
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    rclpy.init()
    node = TurnSlipCheck(wz, duration)
    deadline = time.monotonic() + duration + 10.0
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
