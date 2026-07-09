"""LaserScan 扇区测距 — 绕障三扇区（上/中/下）+ 分区判断。"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass

import numpy as np
from sensor_msgs.msg import LaserScan


class ObstacleZone(enum.Enum):
    FRONT_BLOCKED = "front_blocked"
    BESIDE = "beside"
    PAST = "past"
    LANE_OPEN = "lane_open"


@dataclass
class SideSectors:
    """障碍侧三扇区：上(前) / 中(侧) / 下(后)。"""

    upper: float
    mid: float
    lower: float

    def min_all(self) -> float:
        return min(self.upper, self.mid, self.lower)

    def cleared(self, gone: float) -> bool:
        return self.min_all() > gone

    def side_ready_for_turn(self, rm_clear: float, rl_clear: float) -> bool:
        """CREEP #0/#1 共用：rm 开阔（右侧无障碍）+ rl 放宽（考虑车身）。"""
        return self.mid > rm_clear and self.lower > rl_clear

    def side_cleared_creep0(
        self,
        rl_clear: float,
        rm_min_optional: float = 0.0,
    ) -> bool:
        """兼容旧接口 — 请用 side_ready_for_turn。"""
        if rm_min_optional > 0.0:
            return self.mid > rm_min_optional and self.lower > rl_clear
        return self.lower > rl_clear

    def side_cleared_creep1(self, rm_clear: float, rl_clear: float) -> bool:
        return self.side_ready_for_turn(rm_clear, rl_clear)

    def side_cleared_creep2(self, rm_clear: float, rl_clear: float) -> bool:
        """第三段辅助：侧向也较空（主判据仍是前方畅通）。"""
        return self.side_ready_for_turn(rm_clear, rl_clear)


@dataclass
class ScanMetrics:
    d_front: float
    d_left: float
    d_right: float
    d_follow_left: float
    d_follow_right: float
    d_corner_left: float
    d_corner_right: float
    d_lu: float
    d_lm: float
    d_ll: float
    d_ru: float
    d_rm: float
    d_rl: float
    n_valid: int

    def obstacle_side_sectors(self, obstacle_on_left: bool) -> SideSectors:
        if obstacle_on_left:
            return SideSectors(self.d_lu, self.d_lm, self.d_ll)
        return SideSectors(self.d_ru, self.d_rm, self.d_rl)

    def obstacle_side_full(self, obstacle_on_left: bool) -> float:
        return self.d_left if obstacle_on_left else self.d_right

    def open_side_full(self, obstacle_on_left: bool) -> float:
        return self.d_right if obstacle_on_left else self.d_left

    def corner_obstacle_side(self, obstacle_on_left: bool) -> float:
        return self.d_corner_left if obstacle_on_left else self.d_corner_right


def classify_obstacle_zone(
    m: ScanMetrics,
    obstacle_on_left: bool,
    *,
    d_detect: float,
    d_clear: float,
    d_front_open: float,
    d_obstacle_near: float,
    d_obstacle_gone: float,
    d_lane_clear: float,
) -> ObstacleZone:
    sectors = m.obstacle_side_sectors(obstacle_on_left)
    d_obs = sectors.min_all()
    d_open = m.open_side_full(obstacle_on_left)

    if m.d_front < d_detect:
        return ObstacleZone.FRONT_BLOCKED
    if sectors.cleared(d_obstacle_gone) and m.d_front > d_clear:
        if min(m.d_left, m.d_right) > d_lane_clear and d_open > d_lane_clear:
            return ObstacleZone.LANE_OPEN
        return ObstacleZone.PAST
    if d_obs < d_obstacle_near and m.d_front > d_front_open:
        return ObstacleZone.BESIDE
    if m.d_front > d_clear and d_obs < d_obstacle_near:
        return ObstacleZone.BESIDE
    return ObstacleZone.FRONT_BLOCKED


def _sector_min(
    ranges: np.ndarray,
    angles: np.ndarray,
    amin_deg: float,
    amax_deg: float,
    rmin: float,
    rmax: float,
) -> float:
    amin = math.radians(amin_deg)
    amax = math.radians(amax_deg)
    mask = (angles >= amin) & (angles <= amax)
    if not np.any(mask):
        return float("inf")
    vals = ranges[mask]
    vals = vals[np.isfinite(vals)]
    vals = vals[(vals >= rmin) & (vals <= rmax)]
    if vals.size == 0:
        return float("inf")
    return float(np.min(vals))


def compute_scan_metrics(
    scan: LaserScan,
    front_half_deg: float = 15.0,
    side_min_deg: float = 15.0,
    side_max_deg: float = 90.0,
    follow_half_deg: float = 30.0,
    range_min_valid: float = 0.12,
    range_max_valid: float = 10.0,
    right_upper: tuple[float, float] = (-55.0, -20.0),
    right_mid: tuple[float, float] = (-90.0, -55.0),
    right_lower: tuple[float, float] = (-135.0, -90.0),
    left_upper: tuple[float, float] = (20.0, 55.0),
    left_mid: tuple[float, float] = (55.0, 90.0),
    left_lower: tuple[float, float] = (90.0, 135.0),
) -> ScanMetrics:
    n = len(scan.ranges)
    angles = scan.angle_min + np.arange(n, dtype=np.float64) * scan.angle_increment
    ranges = np.asarray(scan.ranges, dtype=np.float64)

    rkw = dict(rmin=range_min_valid, rmax=range_max_valid)
    d_front = _sector_min(ranges, angles, -front_half_deg, front_half_deg, **rkw)
    d_left = _sector_min(ranges, angles, side_min_deg, side_max_deg, **rkw)
    d_right = _sector_min(ranges, angles, -side_max_deg, -side_min_deg, **rkw)
    d_fl = _sector_min(ranges, angles, side_min_deg, side_min_deg + follow_half_deg, **rkw)
    d_fr = _sector_min(ranges, angles, -(side_min_deg + follow_half_deg), -side_min_deg, **rkw)
    d_cl = _sector_min(ranges, angles, left_upper[0], left_upper[1], **rkw)
    d_cr = _sector_min(ranges, angles, right_upper[0], right_upper[1], **rkw)
    d_lu = _sector_min(ranges, angles, left_upper[0], left_upper[1], **rkw)
    d_lm = _sector_min(ranges, angles, left_mid[0], left_mid[1], **rkw)
    d_ll = _sector_min(ranges, angles, left_lower[0], left_lower[1], **rkw)
    d_ru = _sector_min(ranges, angles, right_upper[0], right_upper[1], **rkw)
    d_rm = _sector_min(ranges, angles, right_mid[0], right_mid[1], **rkw)
    d_rl = _sector_min(ranges, angles, right_lower[0], right_lower[1], **rkw)

    valid = np.isfinite(ranges) & (ranges >= range_min_valid) & (ranges <= range_max_valid)
    return ScanMetrics(
        d_front=d_front,
        d_left=d_left,
        d_right=d_right,
        d_follow_left=d_fl,
        d_follow_right=d_fr,
        d_corner_left=d_cl,
        d_corner_right=d_cr,
        d_lu=d_lu,
        d_lm=d_lm,
        d_ll=d_ll,
        d_ru=d_ru,
        d_rm=d_rm,
        d_rl=d_rl,
        n_valid=int(np.count_nonzero(valid)),
    )
