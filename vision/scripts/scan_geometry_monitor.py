#!/usr/bin/env python3
"""订阅 /scan，实时打印扇区测距（P2-1 验证）。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from scan_geometry import classify_obstacle_zone, compute_scan_metrics  # noqa: E402


class ScanGeometryMonitor(Node):
    def __init__(self, cfg: dict, rate_hz: float) -> None:
        super().__init__("scan_geometry_monitor")
        self.th = cfg["thresholds"]
        self.sec = cfg["sectors"]
        self.topic = cfg["topics"]["scan"]
        self.print_every = max(1, int(round(rate_hz / 5.0)))  # ~5 Hz 打印
        self.count = 0
        self.create_subscription(LaserScan, self.topic, self._on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"监听 {self.topic}，Ctrl+C 退出")

    def _on_scan(self, msg: LaserScan) -> None:
        self.count += 1
        if self.count % self.print_every != 0:
            return
        m = compute_scan_metrics(
            msg,
            front_half_deg=float(self.sec["front_half_deg"]),
            side_min_deg=float(self.sec["side_min_deg"]),
            side_max_deg=float(self.sec["side_max_deg"]),
            follow_half_deg=float(self.sec["follow_half_deg"]),
            range_min_valid=float(self.th["range_min_valid"]),
            range_max_valid=float(self.th["range_max_valid"]),
        )
        th = self.th
        kw = dict(
            d_detect=float(th["D_detect"]),
            d_clear=float(th["D_clear"]),
            d_front_open=float(th["D_front_open"]),
            d_obstacle_near=float(th["D_obstacle_near"]),
            d_obstacle_gone=float(th["D_obstacle_gone"]),
            d_lane_clear=float(th["D_lane_clear"]),
        )
        z_left_detour = classify_obstacle_zone(m, obstacle_on_left=False, **kw).value
        z_right_detour = classify_obstacle_zone(m, obstacle_on_left=True, **kw).value
        detect = "STOP" if m.d_front < float(th["D_detect"]) else "ok"
        line = (
            f"d_front={m.d_front:5.2f} [{detect}]  "
            f"R:ru={m.d_ru:.2f} rm={m.d_rm:.2f} rl={m.d_rl:.2f}  "
            f"L:lu={m.d_lu:.2f} lm={m.d_lm:.2f} ll={m.d_ll:.2f}  "
            f"zone(L绕)={z_left_detour}  zone(R绕)={z_right_detour}"
        )
        print(line, flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description="雷达扇区测距监视")
    parser.add_argument(
        "--config",
        type=Path,
        default=CAMERA_ROOT / "config" / "rect_detour.yaml",
    )
    parser.add_argument("--rate", type=float, default=10.0, help="scan 回调频率参考")
    args = parser.parse_args()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))

    rclpy.init()
    node = ScanGeometryMonitor(cfg, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
