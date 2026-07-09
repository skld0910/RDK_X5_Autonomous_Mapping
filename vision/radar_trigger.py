"""雷达测距门控 — 视觉识别 + 前方距离 ≤ 标定值 才允许触发行为。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

from scan_geometry import ScanMetrics, compute_scan_metrics
from sensor_msgs.msg import LaserScan


@dataclass
class RadarTriggerConfig:
    enabled: bool = True
    trigger_max_m: float = 0.30
    trigger_min_m: float = 0.12
    front_half_deg: float = 15.0
    range_min_valid: float = 0.12
    range_max_valid: float = 10.0
    stale_timeout_sec: float = 0.5


def load_radar_trigger_config(master: dict[str, Any]) -> RadarTriggerConfig:
    rt = master.get("radar_trigger") or {}
    return RadarTriggerConfig(
        enabled=bool(rt.get("enabled", True)),
        trigger_max_m=float(rt.get("trigger_max_m", rt.get("trigger_distance_m", 0.30))),
        trigger_min_m=float(rt.get("trigger_min_m", 0.12)),
        front_half_deg=float(rt.get("front_half_deg", 15.0)),
        range_min_valid=float(rt.get("range_min_valid", 0.12)),
        range_max_valid=float(rt.get("range_max_valid", 10.0)),
        stale_timeout_sec=float(rt.get("stale_timeout_sec", 0.5)),
    )


def metrics_from_scan(scan: LaserScan, cfg: RadarTriggerConfig) -> ScanMetrics:
    return compute_scan_metrics(
        scan,
        front_half_deg=cfg.front_half_deg,
        range_min_valid=cfg.range_min_valid,
        range_max_valid=cfg.range_max_valid,
    )


def check_radar_trigger(
    d_front: float,
    cfg: RadarTriggerConfig,
    *,
    scan_stale: bool,
) -> tuple[bool, str]:
    if not cfg.enabled:
        return True, "距离门控关(纯视觉触发)"
    if scan_stale or not math.isfinite(d_front):
        return False, "雷达无有效读数(/scan 未更新或前方无回波)"
    if d_front > cfg.trigger_max_m:
        return False, f"d_front={d_front:.2f}m>{cfg.trigger_max_m:.2f}m(需≤{cfg.trigger_max_m*100:.0f}cm)"
    if d_front < cfg.trigger_min_m:
        return False, f"d_front={d_front:.2f}m<{cfg.trigger_min_m:.2f}m(过近/无效)"
    return True, f"d_front={d_front:.2f}m≤{cfg.trigger_max_m:.2f}m(雷达OK)"


def scan_is_stale(last_mono: float, cfg: RadarTriggerConfig, now: float | None = None) -> bool:
    if last_mono <= 0.0:
        return True
    t = time.monotonic() if now is None else now
    return (t - last_mono) > cfg.stale_timeout_sec
