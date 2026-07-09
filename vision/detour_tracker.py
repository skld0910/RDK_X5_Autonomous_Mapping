"""绕障过程位姿记录 — 航向/横向偏差回调原直线。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def normalize_delta(delta: float) -> float:
    return math.atan2(math.sin(delta), math.cos(delta))


@dataclass
class DetourTracker:
    theta0: float | None = None
    x0: float = 0.0
    y0: float = 0.0
    origin_set: bool = False
    turn_error_deg_sum: float = 0.0
    turn_count: int = 0
    leg_actual_deg: list[float] = field(default_factory=list)
    creep_drift_deg: list[float] = field(default_factory=list)

    def set_origin(self, theta: float, x: float, y: float) -> None:
        self.theta0 = theta
        self.x0 = x
        self.y0 = y
        self.origin_set = True

    def reset_detour(self) -> None:
        self.turn_error_deg_sum = 0.0
        self.turn_count = 0
        self.leg_actual_deg.clear()
        self.creep_drift_deg.clear()

    def record_turn_error(self, target_deg: float, actual_deg: float) -> float:
        err = actual_deg - target_deg
        self.turn_error_deg_sum += err
        self.turn_count += 1
        self.leg_actual_deg.append(actual_deg)
        return err

    def record_creep_drift(self, creep_index: int, drift_deg: float) -> None:
        """直行起步偏航 — 仅日志统计，不参与转角命令。"""
        self.creep_drift_deg.append(drift_deg)

    def cumulative_actual_deg(self) -> float:
        return sum(self.leg_actual_deg)

    def cumulative_deviation_deg(self) -> float:
        """累计转弯命令误差（IMU 实测 vs 命令角）。"""
        return self.turn_error_deg_sum

    def yaw_error_rad(self, current_yaw: float) -> float:
        if self.theta0 is None:
            return 0.0
        return normalize_delta(self.theta0 - current_yaw)

    def yaw_error_deg(self, current_yaw: float) -> float:
        return math.degrees(self.yaw_error_rad(current_yaw))

    def lateral_error(self, x: float, y: float) -> float:
        """相对 θ0 原直线的横向偏移（m），左正右负。"""
        if self.theta0 is None or not self.origin_set:
            return 0.0
        dx = x - self.x0
        dy = y - self.y0
        return -dx * math.sin(self.theta0) + dy * math.cos(self.theta0)

    def along_error(self, x: float, y: float) -> float:
        if self.theta0 is None or not self.origin_set:
            return 0.0
        dx = x - self.x0
        dy = y - self.y0
        return dx * math.cos(self.theta0) + dy * math.sin(self.theta0)
