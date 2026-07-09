"""IMU 闭环转弯 — 支持四元数 yaw（精确）与 gz 积分两种模式。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_delta(delta: float) -> float:
    return math.atan2(math.sin(delta), math.cos(delta))


@dataclass
class ImuTurnConfig:
    angle_deg: float = 90.0
    angular_speed: float = 0.25
    tolerance_deg: float = 2.0
    slowdown_deg: float = 25.0
    coast_deg: float = 0.0
    min_slowdown_ratio: float = 0.12
    settle_gz_deg: float = 3.0
    stop_publish_sec: float = 0.8
    settle_timeout_sec: float = 2.0
    max_duration_sec: float = 30.0
    mode: str = "imu_yaw"  # imu_yaw：四元数 yaw；gz_integrate：workplace_qing turn_to_angle 同款 gz·dt 积分
    gyro_bias: float = 0.0   # rad/s，gz_integrate 积分前扣除静止零偏


@dataclass
class ImuTurnState:
    cfg: ImuTurnConfig
    angle_rad: float = field(init=False)
    turn_sign: float = field(init=False)
    turned_rad: float = 0.0
    yaw0: float | None = None
    _last_yaw: float | None = field(default=None, repr=False)
    last_gz: float = 0.0
    last_imu_stamp: object | None = None
    imu_seen: bool = False
    stopping: bool = False
    integrate: bool = True
    stop_started_mono: float | None = None
    start_mono: float = 0.0
    done: bool = False
    final_deg: float = 0.0

    def __post_init__(self) -> None:
        self.angle_rad = math.radians(self.cfg.angle_deg)
        self.turn_sign = 1.0 if self.angle_rad >= 0.0 else -1.0

    def progress_rad(self) -> float:
        if self.turn_sign > 0:
            return max(0.0, self.turned_rad)
        return min(0.0, self.turned_rad)

    def remaining_rad(self) -> float:
        return self.angle_rad - self.progress_rad()

    def stop_threshold_rad(self) -> float:
        # coast > 0：提前发停转，补偿惯性滑移
        return math.radians(self.cfg.tolerance_deg + max(0.0, self.cfg.coast_deg))

    def _update_yaw_progress(self, msg: Imu) -> None:
        """增量 yaw 累加，避免 ±180° 边界把 +75° 误判成 ~180°。"""
        q = msg.orientation
        if abs(q.w) < 1e-6 and abs(q.z) < 1e-6:
            return
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if self._last_yaw is None:
            self.yaw0 = yaw
            self._last_yaw = yaw
            self.turned_rad = 0.0
            return
        step = normalize_delta(yaw - self._last_yaw)
        self._last_yaw = yaw
        self.turned_rad += step

    def on_imu(self, msg: Imu) -> None:
        stamp = msg.header.stamp
        if self.cfg.mode == "gz_integrate" and self.last_imu_stamp is not None and self.integrate and not self.stopping:
            dt = _stamp_sec(stamp) - _stamp_sec(self.last_imu_stamp)
            if 0.0 < dt < 0.5:
                gz = msg.angular_velocity.z - self.cfg.gyro_bias
                self.turned_rad += gz * dt
        elif self.cfg.mode == "imu_yaw" and not self.stopping:
            self._update_yaw_progress(msg)

        self.last_imu_stamp = stamp
        self.last_gz = msg.angular_velocity.z
        self.imu_seen = True

    def _progress_label(self) -> str:
        if self.cfg.mode == "imu_yaw":
            return "IMU yaw"
        return "IMU 积分"

    def step(self, now_mono: float) -> tuple[Twist, str | None]:
        twist = Twist()
        if self.done:
            return twist, None

        if self.stopping:
            elapsed = now_mono - (self.stop_started_mono or now_mono)
            settled = abs(self.last_gz) <= math.radians(self.cfg.settle_gz_deg)
            timed_out = elapsed >= self.cfg.stop_publish_sec + self.cfg.settle_timeout_sec
            if elapsed >= self.cfg.stop_publish_sec and (settled or timed_out):
                self.done = True
                self.integrate = False
                self.final_deg = math.degrees(self.progress_rad())
                err = self.final_deg - self.cfg.angle_deg
                return twist, (
                    f"转弯完成: {self._progress_label()} {self.final_deg:+.1f}° "
                    f"(目标 {self.cfg.angle_deg:+.1f}°, 误差 {err:+.1f}°)"
                )
            return twist, None

        elapsed = now_mono - self.start_mono
        if elapsed > self.cfg.max_duration_sec:
            self.stopping = True
            self.stop_started_mono = now_mono
            return twist, (
                f"转弯超时 {elapsed:.1f}s，当前 "
                f"{math.degrees(self.progress_rad()):+.1f}°，强制停车"
            )

        if not self.imu_seen:
            twist.angular.z = self.turn_sign * self.cfg.angular_speed
            return twist, None

        remaining = self.remaining_rad()
        stop_threshold = self.stop_threshold_rad()
        tol = math.radians(self.cfg.tolerance_deg)

        if abs(remaining) <= stop_threshold:
            self.stopping = True
            self.integrate = False
            self.stop_started_mono = now_mono
            extra = f", coast {self.cfg.coast_deg}°" if self.cfg.coast_deg > 0 else ""
            return twist, (
                f"到达目标{extra}: {math.degrees(self.progress_rad()):+.1f}°"
            )
        if self.turn_sign > 0 and remaining < -tol:
            self.stopping = True
            self.integrate = False
            self.stop_started_mono = now_mono
            return twist, f"过冲停止: {math.degrees(self.progress_rad()):+.1f}°"
        if self.turn_sign < 0 and remaining > tol:
            self.stopping = True
            self.integrate = False
            self.stop_started_mono = now_mono
            return twist, f"过冲停止: {math.degrees(self.progress_rad()):+.1f}°"

        wz = self.turn_sign * self.cfg.angular_speed
        slowdown = math.radians(self.cfg.slowdown_deg)
        if abs(remaining) < slowdown:
            ratio = abs(remaining) / slowdown
            wz *= max(self.cfg.min_slowdown_ratio, ratio)
        twist.angular.z = wz
        return twist, None
