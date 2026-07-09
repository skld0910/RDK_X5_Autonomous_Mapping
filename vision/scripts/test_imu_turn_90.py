#!/usr/bin/env python3
"""单独测试 IMU 闭环转 90° — 不启摄像头。"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))
from imu_turn import ImuTurnConfig, ImuTurnState  # noqa: E402


class TurnTestNode(Node):
    def __init__(self, cfg: dict) -> None:
        super().__init__("imu_turn_test")
        m = cfg.get("motion", {})
        turn_cfg = ImuTurnConfig(
            angle_deg=float(m.get("turn_deg", 90.0)),
            angular_speed=float(m.get("angular_z", 0.25)),
            tolerance_deg=float(m.get("turn_tolerance_deg", 2.0)),
            slowdown_deg=float(m.get("turn_slowdown_deg", 25.0)),
            coast_deg=float(m.get("turn_coast_deg", 0.0)),
            mode=str(m.get("turn_mode", "imu_yaw")),
        )
        self.state = ImuTurnState(cfg=turn_cfg)
        self.state.start_mono = time.monotonic()
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        topic = m.get("imu_topic", "/imu")
        self.create_subscription(Imu, topic, self._on_imu, 10)
        self.create_timer(0.05, self._step)
        self.get_logger().info(
            f"IMU 转弯测试: {turn_cfg.angle_deg:+.0f}°  mode={turn_cfg.mode}  "
            f"tol=±{turn_cfg.tolerance_deg}°  topic={topic}"
        )

    def _on_imu(self, msg: Imu) -> None:
        self.state.on_imu(msg)
        if self.state.imu_seen and not hasattr(self, "_logged_imu"):
            self._logged_imu = True
            self.get_logger().info(
                f"IMU 已连接 gz={math.degrees(self.state.last_gz):+.1f}°/s"
            )

    def _step(self) -> None:
        twist, log_msg = self.state.step(time.monotonic())
        self.pub.publish(twist)
        if log_msg and not self.state.done:
            self.get_logger().info(log_msg)
        if self.state.done:
            self.get_logger().info(log_msg or "完成")
            self.pub.publish(Twist())
            raise SystemExit(0)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--calib",
        type=Path,
        default=CAMERA_ROOT / "config" / "blur_calib.yaml",
    )
    args = parser.parse_args()
    cfg = yaml.safe_load(args.calib.read_text(encoding="utf-8"))

    rclpy.init()
    node = TurnTestNode(cfg)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
