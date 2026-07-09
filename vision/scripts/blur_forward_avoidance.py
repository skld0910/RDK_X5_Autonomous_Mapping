#!/usr/bin/env python3
"""
第一阶段动态验证：小车前进 → blur 触发 → 停车 → 转 90°

用法:
  终端1: /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh
  终端2: python3 blur_forward_avoidance.py

仅测采集频率（不发 cmd_vel）:
  python3 blur_forward_avoidance.py --monitor-only
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections import deque
from enum import Enum, auto
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(CAMERA_ROOT / "embodied_competition" / "code"))

from capture_util import V4L2MjpegCapture, blur_score  # noqa: E402
from imu_turn import ImuTurnConfig, ImuTurnState  # noqa: E402
from uncertainty_core import normalize_blur  # noqa: E402


class Phase(Enum):
    WARMUP = auto()
    CRUISE = auto()
    STOP = auto()
    TURN = auto()
    DONE = auto()


def load_calib(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def should_stop(s_blur: float, u_blur: float, cfg: dict) -> bool:
    tr = cfg["trigger"]
    unc = cfg["uncertainty"]
    return s_blur < tr["s_blur_stop"] or u_blur >= unc["u_threshold_stop"]


def u_from_blur(s_blur: float, cfg: dict) -> float:
    bn = cfg["blur_normalize"]
    b = normalize_blur(s_blur, low=bn["low"], high=bn["high"])
    return float(max(0.0, min(1.0, 1.0 - b)))


class BlurForwardAvoidance(Node):
    def __init__(self, args: argparse.Namespace, cfg: dict) -> None:
        super().__init__("blur_forward_avoidance")
        self.args = args
        self.cfg = cfg
        self.motion = cfg.get("motion", {})
        self.cam_cfg = cfg["camera"]

        self.cap = V4L2MjpegCapture(
            device=self.cam_cfg["device"],
            width=int(self.cam_cfg["width"]),
            height=int(self.cam_cfg["height"]),
        )
        self.cmd_pub = self.create_publisher(Twist, args.cmd_vel_topic, 10)

        self.phase = Phase.WARMUP
        self.hit_streak = 0
        self.baseline_blur: deque[float] = deque(maxlen=10)
        self.warmup_left = int(self.motion.get("warmup_frames", 2))
        self.turn_state: ImuTurnState | None = None
        self._last_turn_log = 0.0

        tr = cfg["trigger"]
        self.need_hits = int(tr.get("consecutive_frames", 2))
        self.min_cruise_frames = int(tr.get("min_cruise_frames", 4))
        self.use_relative = bool(tr.get("use_relative_trigger", False))
        self.cruise_frames = 0

        self.get_logger().info(
            f"标定: 停车距离≈{cfg.get('trigger_distance_m', 0.15)}m  "
            f"模式={tr.get('mode', 's_blur_only')}  "
            f"S_blur_stop<{tr['s_blur_stop']}  "
            f"线速度={self.motion.get('linear_x', 0.03)}m/s"
        )
        if args.monitor_only:
            self.get_logger().info("monitor-only: 不发 /cmd_vel")
        else:
            self.get_logger().info("请确认车前无障碍物再启动；障碍物放在 >60cm 处")
            imu_topic = self.motion.get("imu_topic", "/imu")
            self.get_logger().info(
                f"转弯: IMU 闭环 {self.motion.get('turn_deg', 90)}° "
                f"topic={imu_topic} (需 run_chassis.sh 已发布 /imu)"
            )
            self.create_subscription(
                Imu, imu_topic, self._on_imu, 10
            )

        self.timer = self.create_timer(0.05, self._tick)

    def _on_imu(self, msg: Imu) -> None:
        if self.turn_state is not None:
            self.turn_state.on_imu(msg)

    def _publish_cmd(self, linear_x: float = 0.0, angular_z: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def _stop(self) -> None:
        self._publish_cmd(0.0, 0.0)

    def _evaluate(self, frame) -> tuple[float, float, bool, str]:
        s = blur_score(frame)
        u = u_from_blur(s, self.cfg)
        tr = self.cfg["trigger"]
        mode = tr.get("mode", "s_blur_only")
        reasons: list[str] = []

        if mode in ("s_blur_only", "both") and s < tr["s_blur_stop"]:
            reasons.append(f"S_blur<{tr['s_blur_stop']}")
        if mode == "both" and u >= self.cfg["uncertainty"]["u_threshold_stop"]:
            reasons.append(f"U>={self.cfg['uncertainty']['u_threshold_stop']}")
        if self.use_relative and self.baseline_blur:
            ratio = float(tr.get("s_blur_ratio", 0.22))
            baseline = sum(self.baseline_blur) / len(self.baseline_blur)
            if s < baseline * ratio:
                reasons.append(f"相对基准×{ratio}")

        hit = len(reasons) > 0
        return s, u, hit, "+".join(reasons) if reasons else "ok"

    def _tick(self) -> None:
        if self.phase == Phase.DONE:
            return

        if self.phase == Phase.TURN:
            self._turn_step()
            return

        # 采帧（阻塞 ~0.5s，稳态约 1.8Hz）
        frame = self.cap.read()
        if frame is None:
            self.get_logger().warn("采帧失败")
            return

        s_blur, u_blur, hit, reason = self._evaluate(frame)
        hz = self.cap.estimated_hz

        if self.phase == Phase.WARMUP:
            self.get_logger().info(
                f"[warmup] S_blur={s_blur:.1f}  capture={self.cap.last_capture_ms:.0f}ms (~{hz:.1f}Hz)"
            )
            self.warmup_left -= 1
            if self.warmup_left <= 0:
                self.phase = Phase.CRUISE if not self.args.monitor_only else Phase.DONE
                if self.args.monitor_only:
                    self.get_logger().info("monitor-only 结束（已完成 warmup + 1 帧）")
                else:
                    self.get_logger().info("warmup 完成，开始前进")
            return

        if self.phase == Phase.CRUISE:
            self.cruise_frames += 1
            if not hit:
                self.baseline_blur.append(s_blur)
                self.hit_streak = 0
                lx = float(self.motion.get("linear_x", 0.03))
                self._publish_cmd(lx, 0.0)
                self.get_logger().info(
                    f"[cruise #{self.cruise_frames}] S_blur={s_blur:.1f} U={u_blur:.2f}  "
                    f"~{hz:.1f}Hz  → 前进"
                )
            elif self.cruise_frames < self.min_cruise_frames:
                self.hit_streak = 0
                lx = float(self.motion.get("linear_x", 0.03))
                self._publish_cmd(lx, 0.0)
                self.get_logger().warn(
                    f"[cruise #{self.cruise_frames}] 忽略早期触发({reason}) "
                    f"S_blur={s_blur:.1f} — 需先前进≥{self.min_cruise_frames}帧"
                )
            else:
                self.hit_streak += 1
                self._stop()
                self.get_logger().warn(
                    f"[detect] {reason}  S_blur={s_blur:.1f} U={u_blur:.2f}  "
                    f"命中 {self.hit_streak}/{self.need_hits}"
                )
                if self.hit_streak >= self.need_hits:
                    self.phase = Phase.STOP
                    self._on_stop(s_blur, u_blur, reason)
            return

        if self.phase == Phase.STOP:
            return

    def _on_stop(self, s_blur: float, u_blur: float, reason: str) -> None:
        self.get_logger().warn(
            f"*** 停车触发 [{reason}] *** S_blur={s_blur:.1f} U={u_blur:.2f}  "
            f"(目标距离≈{self.cfg.get('trigger_distance_m', 0.15)}m)"
        )
        if self.args.no_turn:
            self.phase = Phase.DONE
            self.get_logger().info("--no-turn: 仅停车，不转弯")
            return

        turn_deg = float(self.motion.get("turn_deg", 90.0))
        turn_cfg = ImuTurnConfig(
            angle_deg=turn_deg,
            angular_speed=float(self.motion.get("angular_z", 0.25)),
            tolerance_deg=float(self.motion.get("turn_tolerance_deg", 2.0)),
            slowdown_deg=float(self.motion.get("turn_slowdown_deg", 25.0)),
            coast_deg=float(self.motion.get("turn_coast_deg", 0.0)),
            mode=str(self.motion.get("turn_mode", "imu_yaw")),
        )
        self.turn_state = ImuTurnState(cfg=turn_cfg)
        self.turn_state.start_mono = time.monotonic()
        self.phase = Phase.TURN
        self.get_logger().info(
            f"开始 IMU 闭环转弯 {turn_deg:+.0f}°  mode={turn_cfg.mode}  "
            f"tol=±{turn_cfg.tolerance_deg}°  wz_max={turn_cfg.angular_speed}"
        )

    def _turn_step(self) -> None:
        if self.turn_state is None:
            return
        now = time.monotonic()
        twist, log_msg = self.turn_state.step(now)
        self.cmd_pub.publish(twist)

        if log_msg and not self.turn_state.done:
            self.get_logger().info(log_msg)

        if now - self._last_turn_log >= 1.0 and self.turn_state.imu_seen and not self.turn_state.done:
            prog = math.degrees(self.turn_state.progress_rad())
            self.get_logger().info(
                f"[turn] IMU yaw {prog:+.1f}° / {self.turn_state.cfg.angle_deg:+.0f}°  "
                f"gz={math.degrees(self.turn_state.last_gz):+.1f}°/s"
            )
            self._last_turn_log = now

        if self.turn_state.done:
            self._stop()
            self.get_logger().info(log_msg or "=== 转弯完成 ===")
            self.phase = Phase.DONE
            self.turn_state = None


def main() -> int:
    parser = argparse.ArgumentParser(description="blur 前进避障（第一阶段）")
    parser.add_argument(
        "--calib",
        type=Path,
        default=CAMERA_ROOT / "config" / "blur_calib.yaml",
    )
    parser.add_argument("--cmd-vel-topic", default="/cmd_vel")
    parser.add_argument("--monitor-only", action="store_true", help="只测采集频率，不发速度")
    parser.add_argument("--no-turn", action="store_true", help="停车后不转弯")
    args = parser.parse_args()

    cfg = load_calib(args.calib)

    rclpy.init()
    node = BlurForwardAvoidance(args, cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
