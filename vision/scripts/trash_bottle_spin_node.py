#!/usr/bin/env python3
"""Bottle 行为基类 — 巡航、IMU 转圈、复检、绕障的状态机。

TrashBottleSpinNode 是 vision_behavior_node 的父类，也可单独 run-bottle 运行。

状态（Phase）：
  WARMUP      摄像头预热 + YOLO 就绪门控（gate_cruise）
  CRUISE_FWD  慢速前进 + YOLO 检测
  SPIN_360    原地 IMU 转 360°
  RECHECK     转圈后静止复检 bottle 是否仍在
  DETOUR      委托 RectDetourNode 矩形绕障
  RESUME_FWD  绕障/复检结束后恢复前进
"""

from __future__ import annotations

import argparse
import enum
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Int8, String

CAMERA_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(SCRIPTS_ROOT))

from capture_util import open_fast_capture  # noqa: E402
from imu_turn import ImuTurnConfig, ImuTurnState, normalize_delta, yaw_from_quat  # noqa: E402
from trash_bottle_yolo import (  # noqa: E402
    BottleDetection,
    bottle_passes_threshold,
    bottle_trigger_reason,
    bottle_triggers,
    bottle_zone_summary,
    detect_bottle_from_frame,
    load_trash_bottle_config,
    set_daemon,
)
from yolo_bpu_daemon import YoloBpuDaemon  # noqa: E402

try:
    from rect_detour_node import RectDetourNode, Side, load_config as load_detour_config  # noqa: E402
except ImportError:
    RectDetourNode = None  # type: ignore
    Side = None  # type: ignore
    load_detour_config = None  # type: ignore


class Phase(enum.Enum):
    """行为阶段 — 字符串会发布到 /trash_pickup/state 或 /vision_behavior/state。"""

    WARMUP = "WARMUP"              # 预热 + YOLO 门控，尚未巡航
    CRUISE_FWD = "CRUISE_FWD"      # 匀速前进并检测
    BOTTLE_CONFIRM = "BOTTLE_CONFIRM"
    SPIN_360 = "SPIN_360"          # 原地转圈
    REALIGN_YAW = "REALIGN_YAW"    # 转圈后航向回正
    RECHECK = "RECHECK"            # 转圈结束静止复检
    DETOUR = "DETOUR"              # 矩形绕障中（cmd_vel 由 rect_detour 发）
    RESUME_FWD = "RESUME_FWD"      # 短暂恢复前进的一帧过渡
    DONE = "DONE"


class TrashBottleSpinNode(Node):
    def __init__(self, args: argparse.Namespace, cfg: dict) -> None:
        super().__init__("trash_bottle_spin_node")
        self.args = args
        self.cfg = cfg

        topics = cfg.get("topics", {})
        cmd_topic = topics.get("cmd_vel", args.cmd_vel_topic)
        imu_topic = topics.get("imu", args.imu_topic)
        self._imu_topic = imu_topic
        self._setup_imu_subscription(imu_topic)

        self.cap = open_fast_capture(
            device=args.camera_device,
            width=args.width,
            height=args.height,
            backend=getattr(args, "capture_backend", "auto"),
            pipeline=getattr(args, "capture_pipeline", True),
        )
        self._last_vision_frame_id = -1
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.state_pub = self.create_publisher(String, "/trash_pickup/state", 10)
        self.bottle_detected_pub = self.create_publisher(Bool, "/trash_pickup/bottle_detected", 10)
        self.bottle_score_pub = self.create_publisher(Float32, "/trash_pickup/bottle_score", 10)
        self.spin_done_pub = self.create_publisher(Bool, "/trash_pickup/spin_done", 10)
        self.recheck_result_pub = self.create_publisher(Int8, "/trash_pickup/recheck_result", 10)
        self.bottle_cleared_pub = self.create_publisher(Bool, "/trash_pickup/bottle_cleared", 10)

        self.phase = Phase.WARMUP
        self.confirm_streak = 0
        self.spin_loops = 0
        self.turn_state: ImuTurnState | None = None
        self.warmup_left = 2
        self._busy = False
        self._work_dir = Path("/tmp/trash_bottle_yolo")
        self._yolo_infer_timeout = float(
            cfg.get("yolo", {}).get("infer_timeout_sec", 0.28)
        )
        self._init_yolo_gate(cfg.get("yolo") or {})
        self._imu_count = 0
        self._last_imu_mono = 0.0
        self._gz_bias_samples: list[float] = []
        self._chassis_warned = False
        self._yolo_daemon: YoloBpuDaemon | None = None

        spin = cfg["spin"]
        self.turn_template = ImuTurnConfig(
            angle_deg=float(spin["angle_deg"]),
            angular_speed=float(spin["angular_speed"]),
            tolerance_deg=float(spin["tolerance_deg"]),
            coast_deg=float(spin.get("coast_deg", 5.0)),
            slowdown_deg=float(spin.get("slowdown_deg", 25.0)),
            min_slowdown_ratio=float(spin.get("min_slowdown_ratio", 0.15)),
            settle_gz_deg=float(spin.get("settle_gz_deg", 3.0)),
            stop_publish_sec=float(spin.get("stop_publish_sec", 1.0)),
            settle_timeout_sec=float(spin.get("settle_timeout_sec", 2.0)),
            max_duration_sec=float(spin.get("max_duration_sec", 60.0)),
            mode=str(spin.get("mode", "gz_integrate")),
        )
        self._last_spin_log_mono = 0.0
        recheck = cfg.get("recheck", {})
        self._recheck_settle_sec = float(recheck.get("settle_sec", 0.10))
        self._recheck_capture_timeout = int(recheck.get("capture_timeout_sec", 5))
        self._recheck_capture_retries = int(recheck.get("capture_retries", 2))
        self._recheck_after_mono = 0.0
        self._detour_node: RectDetourNode | None = None
        self._executor = None
        self._detour_done_pub = self.create_publisher(Bool, "/trash_pickup/detour_done", 10)
        self._current_yaw: float | None = None
        self._spin_yaw0: float | None = None
        realign = cfg.get("realign", {})
        self._realign_enabled = bool(realign.get("enabled", True))
        self._realign_skip_deg = float(realign.get("skip_tolerance_deg", 2.0))
        self._realign_template = ImuTurnConfig(
            angle_deg=0.0,
            angular_speed=float(realign.get("angular_speed", 0.22)),
            tolerance_deg=float(realign.get("tolerance_deg", 1.5)),
            coast_deg=float(realign.get("coast_deg", 2.0)),
            slowdown_deg=float(realign.get("slowdown_deg", 25.0)),
            min_slowdown_ratio=float(realign.get("min_slowdown_ratio", 0.12)),
            settle_gz_deg=float(realign.get("settle_gz_deg", 3.0)),
            stop_publish_sec=float(realign.get("stop_publish_sec", 0.8)),
            settle_timeout_sec=float(realign.get("settle_timeout_sec", 2.0)),
            max_duration_sec=float(realign.get("max_duration_sec", 20.0)),
            mode="imu_yaw",
        )

        if not args.mock_yolo:
            self._yolo_daemon = None

        if not args.dry_run and not args.mock_yolo:
            self.create_subscription(String, "/rect_detour/state", self._on_detour_state, 10)

        confirm = cfg.get("confirm", {})
        gate_txt = (
            f"YOLO门控=开 probe≥{self._yolo_ready_probe_need}帧"
            if self._yolo_gate_enabled()
            else "YOLO门控=关"
        )
        self.get_logger().info(
            f"bottle 阈值: 触发 score≥{cfg['confidence']['min_score']}  "
            f"复检 score≥{cfg['confidence']['recheck_min_score']}  "
            f"矩形区={bottle_zone_summary(cfg)}  "
            f"vision_hz={confirm.get('vision_hz', 1.5)}  "
            f"采集={getattr(self.cap, 'backend', 'unknown')}  "
            f"YOLO超时={self._yolo_infer_timeout:.2f}s  "
            f"{gate_txt}  "
            f"复检等待={self._recheck_settle_sec}s  "
            f"转圈={spin.get('angular_speed', 0.22)}rad/s  "
            f"max_loops={spin.get('max_loops', 1)}  "
            f"回正={'开' if self._realign_enabled else '关'}  "
            f"detour={cfg.get('detour', {}).get('mode', 'radar')}  "
            f"detour={'开' if cfg.get('detour', {}).get('enabled', True) and not args.no_detour else '关'}  "
            f"dry_run={args.dry_run} mock_yolo={args.mock_yolo}"
        )
        self._publish_state()
        self.create_timer(0.05, self._control_tick)
        vision_hz = float(cfg.get("confirm", {}).get("vision_hz", 1.5))
        self.create_timer(1.0 / vision_hz, self._vision_tick)

    def _init_yolo_gate(self, yolo_cfg: dict) -> None:
        """读取 dual_behaviors.yaml → yolo 段，配置冷启动/运行时 BPU 就绪门控。

        gate_cruise=true 时：未通过门控前 _control_tick 不发前进速度。
        绕障完成若 daemon 未重启，_yolo_cruise_ready 保持 True，立即恢复识别。
        """
        gate = bool(yolo_cfg.get("gate_cruise", True))
        if self.args.dry_run or self.args.mock_yolo:
            gate = False
        self._yolo_gate_enabled_flag = gate
        self._yolo_ready_probe_need = max(1, int(yolo_cfg.get("ready_probe_frames", 3)))
        self._yolo_ready_max_wait_sec = float(yolo_cfg.get("ready_max_wait_sec", 30.0))
        self._yolo_ready_min_wait_sec = float(yolo_cfg.get("ready_min_wait_sec", 3.0))
        self._yolo_runtime_fail_streak_limit = max(
            1, int(yolo_cfg.get("runtime_pause_fail_streak", 5))
        )
        self._yolo_cruise_ready = not gate
        self._yolo_probe_ok_streak = 0
        self._yolo_probe_started_mono = 0.0
        self._yolo_probe_last_log_mono = 0.0
        self._yolo_infer_fail_streak = 0
        self._awaiting_yolo_ready = False

    def _yolo_gate_enabled(self) -> bool:
        return bool(getattr(self, "_yolo_gate_enabled_flag", False))

    def _reset_yolo_cruise_gate(self, reason: str) -> None:
        if not self._yolo_gate_enabled():
            return
        self._yolo_cruise_ready = False
        self._yolo_probe_ok_streak = 0
        self._yolo_infer_fail_streak = 0
        self._yolo_probe_started_mono = time.monotonic()
        self._awaiting_yolo_ready = True
        if self.phase == Phase.CRUISE_FWD:
            self.phase = Phase.WARMUP
            self.warmup_left = 0
            self._publish_state()
        self.get_logger().warn(
            f"YOLO 就绪门控：暂停巡航，等待 BPU 推理就绪 ({reason})"
        )

    def _note_yolo_inference(self, det) -> None:
        ok = bool(getattr(det, "inference_ok", True)) and not bool(
            getattr(det, "timed_out", False)
        )
        backend = str(getattr(det, "backend", "none"))
        if backend == "none" or not ok:
            self._yolo_infer_fail_streak += 1
            if (
                self._yolo_gate_enabled()
                and self._yolo_cruise_ready
                and self._yolo_infer_fail_streak >= self._yolo_runtime_fail_streak_limit
            ):
                self._reset_yolo_cruise_gate(
                    f"连续{self._yolo_infer_fail_streak}次推理失败/超时"
                )
            return
        self._yolo_infer_fail_streak = 0

    def _yolo_probe_step(self, frame) -> bool:
        """返回 True 表示 YOLO 就绪，可进入 CRUISE_FWD。"""
        if self._yolo_probe_started_mono <= 0.0:
            self._yolo_probe_started_mono = time.monotonic()
        det = self._detect_bottle(frame)
        self._note_yolo_inference(det)
        if det.inference_ok and not det.timed_out and det.backend != "none":
            self._yolo_probe_ok_streak += 1
        else:
            self._yolo_probe_ok_streak = 0

        now = time.monotonic()
        if now - self._yolo_probe_last_log_mono >= 2.0:
            self._yolo_probe_last_log_mono = now
            waited = now - self._yolo_probe_started_mono
            n = len(det.all_detections or [])
            self.get_logger().info(
                f"[yolo-gate] 等待 BPU 就绪 {waited:.1f}s  "
                f"probe={self._yolo_probe_ok_streak}/{self._yolo_ready_probe_need}  "
                f"yolo={det.latency_ms:.0f}ms  dets={n}  "
                f"backend={det.backend}  ok={det.inference_ok}"
            )

        if self._yolo_probe_ok_streak >= self._yolo_ready_probe_need:
            waited = now - self._yolo_probe_started_mono
            if waited < self._yolo_ready_min_wait_sec:
                return False
            self._yolo_cruise_ready = True
            self._awaiting_yolo_ready = False
            self._yolo_infer_fail_streak = 0
            self.get_logger().info(
                f"YOLO BPU 就绪（连续{self._yolo_ready_probe_need}次推理成功），开始巡航"
            )
            return True

        if now - self._yolo_probe_started_mono >= self._yolo_ready_max_wait_sec:
            self.get_logger().error(
                f"YOLO 就绪等待超时 {self._yolo_ready_max_wait_sec:.0f}s — "
                "请检查 BPU 进程/摄像头占用；仍保持停车直至推理成功"
            )
            self._yolo_probe_started_mono = now
        return False

    def _yolo_ready_to_cruise(self) -> bool:
        if not self._yolo_gate_enabled():
            return True
        return bool(self._yolo_cruise_ready)

    def _on_cruise_started(self) -> None:
        self.get_logger().info("warmup 完成，开始巡航检测 bottle")

    def _setup_imu_subscription(self, imu_topic: str) -> None:
        if self.args.dry_run or self.args.mock_yolo:
            return
        # 与 wheeltec_c30d_driver 默认 publisher QoS 一致（depth=10 RELIABLE）
        self.create_subscription(Imu, imu_topic, self._on_imu, 10)

    def prepare_yolo_daemon(self) -> None:
        """必须在 executor.spin() 之前调用。

        在 spin 内的 timer 里启动 YoloBpuDaemon（第二 executor 线程）会导致
        主节点 /imu 订阅永远收不到数据。
        """
        self._ensure_yolo_daemon()

    def schedule_runtime_watchdogs(self) -> None:
        """add_node 之后、executor.spin() 之前调用，确保 2s/3s 从真正 spin 起算。"""
        if self.args.dry_run or self.args.mock_yolo:
            return
        if getattr(self, "_runtime_watchdogs_armed", False):
            return
        self._runtime_watchdogs_armed = True
        self.create_timer(2.0, self._check_chassis_alive)
        self._imu_startup_timer = self.create_timer(3.0, self._log_imu_startup_once)

    def _ensure_yolo_daemon(self) -> None:
        if self.args.mock_yolo or self._yolo_daemon is not None:
            return
        self.get_logger().info("启动 YOLO BPU 常驻 daemon（spin 前预加载）...")
        try:
            self._yolo_daemon = YoloBpuDaemon()
            set_daemon(self._yolo_daemon)
            self.get_logger().info("YOLO daemon 就绪，单次推理约 0.02~0.1s")
        except Exception as exc:
            self.get_logger().error(f"YOLO daemon 启动失败，将用慢速冷启动: {exc}")

    def _wait_imu_ready(self, timeout_sec: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._imu_count > 0:
                return True
            time.sleep(0.05)
        return False

    def _log_imu_startup_once(self) -> None:
        if getattr(self, "_imu_startup_logged", False):
            return
        self._imu_startup_logged = True
        timer = getattr(self, "_imu_startup_timer", None)
        if timer is not None:
            timer.cancel()
        topic = getattr(self, "_imu_topic", "/imu")
        if self._imu_count > 0:
            self.get_logger().info(f"IMU 已就绪 {topic} (已收 {self._imu_count} 条)")
        else:
            self.get_logger().error(
                f"IMU 未收到 {topic} — 请确认 T1 run_chassis.sh 在运行；"
                "若刚重启过 T1，必须 Ctrl+C 后重启 T3"
            )

    def set_executor(self, executor) -> None:
        self._executor = executor

    def _publish_state(self) -> None:
        msg = String()
        msg.data = self.phase.value
        self.state_pub.publish(msg)

    def _on_imu(self, msg: Imu) -> None:
        self._imu_count += 1
        self._last_imu_mono = time.monotonic()
        q = msg.orientation
        if abs(q.w) > 1e-6 or abs(q.z) > 1e-6:
            self._current_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if self.turn_state is None and self.phase in (Phase.WARMUP, Phase.CRUISE_FWD):
            self._gz_bias_samples.append(float(msg.angular_velocity.z))
            if len(self._gz_bias_samples) > 40:
                self._gz_bias_samples.pop(0)
        if self.turn_state is not None:
            self.turn_state.on_imu(msg)

    def _estimate_gyro_bias(self) -> float:
        if not self._gz_bias_samples:
            return 0.0
        return sum(self._gz_bias_samples) / len(self._gz_bias_samples)

    def _on_detour_state(self, msg: String) -> None:
        if self.phase != Phase.DETOUR:
            return
        if "DONE" in msg.data.upper():
            self.get_logger().info("绕障完成，恢复 bottle 巡航")
            done = Bool()
            done.data = True
            self._detour_done_pub.publish(done)
            self._teardown_detour()
            self.phase = Phase.CRUISE_FWD
            self._publish_state()

    def _teardown_detour(self) -> None:
        if self._detour_node is None:
            return
        try:
            if hasattr(self._detour_node, "pause"):
                self._detour_node.pause()
        except Exception:
            pass
        try:
            if self._executor is not None:
                self._executor.remove_node(self._detour_node)
        except Exception:
            pass
        try:
            self._detour_node.destroy_node()
        except Exception:
            pass
        self._detour_node = None

    def _scan_topic_ready(self) -> bool:
        topic = getattr(self, "_scan_topic_name", "/scan")
        try:
            if self.count_publishers(topic) > 0:
                return True
        except Exception:
            pass
        try:
            if any(n == topic for n, _ in self.get_topic_names_and_types()):
                return True
        except Exception:
            pass
        import os
        import subprocess

        env = os.environ.copy()
        env.setdefault("ROS_DOMAIN_ID", "0")
        try:
            return (
                subprocess.run(
                    ["timeout", "2", "ros2", "topic", "info", topic],
                    capture_output=True,
                    env=env,
                ).returncode
                == 0
            )
        except Exception:
            return False

    def _detour_config_path(self) -> Path | None:
        detour = self.cfg.get("detour", {})
        mode = str(detour.get("mode", "radar")).lower()
        if mode == "fixed":
            rel = detour.get("config_fixed", "config/rect_detour_fixed.yaml")
        else:
            rel = detour.get("config_radar", "config/rect_detour.yaml")
        path = CAMERA_ROOT / str(rel)
        return path if path.is_file() else None

    def _detour_side(self) -> "Side | None":
        detour = self.cfg.get("detour", {})
        side = str(detour.get("side", "auto")).lower()
        if Side is None:
            return None
        if side in ("left", "l"):
            return Side.LEFT
        if side in ("right", "r"):
            return Side.RIGHT
        return None

    def _start_detour(self) -> None:
        detour_cfg = self.cfg.get("detour", {})
        if self.args.no_detour or not detour_cfg.get("enabled", True):
            self.get_logger().warn("绕障未启用，恢复前进")
            self._resume_forward()
            return
        if RectDetourNode is None or load_detour_config is None:
            self.get_logger().error("rect_detour_node 不可用，恢复前进")
            self._resume_forward()
            return
        if not self._scan_topic_ready():
            self.get_logger().error(
                "无 /scan 数据，无法绕障。请先启动: "
                "/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh"
            )
            self._resume_forward()
            return

        cfg_path = self._detour_config_path()
        if cfg_path is None:
            self.get_logger().error("绕障配置文件不存在，恢复前进")
            self._resume_forward()
            return

        self._stop()
        if self._detour_node is None:
            detour = load_detour_config(cfg_path)
            self._detour_node = RectDetourNode(detour, dry_run=self.args.dry_run)
            if self._executor is not None:
                self._executor.add_node(self._detour_node)
            else:
                self.get_logger().error("executor 未注入，无法启动绕障")
                self._resume_forward()
                return

        self._detour_node.activate()
        self._detour_node.force_begin_detour(side=self._detour_side(), theta0=None)
        self.phase = Phase.DETOUR
        self._publish_state()
        fixed = self._detour_node.fixed_cfg if hasattr(self._detour_node, "fixed_cfg") else {}
        legs = fixed.get("leg_dist_m", [])
        side = self._detour_side()
        side_txt = side.value if side is not None else "雷达自动"
        self.get_logger().warn(
            f"bottle 复检仍在 → 启动固定距离绕障 ({cfg_path.name})，"
            f"方向={side_txt} leg_dist={legs}"
        )

    def _check_chassis_alive(self) -> None:
        if self.args.dry_run or self._chassis_warned:
            return
        if self._imu_count == 0:
            self._chassis_warned = True
            self.get_logger().error(
                "未收到 /imu 数据！请确认终端1 run_chassis.sh 仍在运行且不要用 Ctrl+C 关闭"
            )
        elif time.monotonic() - self._last_imu_mono > 3.0:
            self.get_logger().warn("/imu 超过 3s 无更新，底盘可能已断开")

    def _should_trigger_spin(self, score: float, h_ratio: float = 0.0) -> bool:
        confirm = self.cfg.get("confirm", {})
        need = int(confirm.get("frames", 1))
        strong = float(confirm.get("strong_hit_score", 0.58))
        if score >= strong:
            return True
        _ = h_ratio
        return self.confirm_streak >= need

    def _update_confirm_streak(self, det: BottleDetection) -> None:
        hold_below = float(self.cfg.get("confirm", {}).get("streak_hold_below", 0.50))
        margin = float(getattr(self, "_bottle_score_margin", 0.0))
        if bottle_triggers(
            det,
            self.cfg,
            recheck=False,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=margin,
        ):
            self.confirm_streak += 1
        elif det.bottle_score < hold_below:
            self.confirm_streak = 0

    def _publish_cmd(self, linear_x: float = 0.0, angular_z: float = 0.0) -> None:
        if self.args.dry_run:
            return
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.cmd_pub.publish(twist)

    def _stop(self) -> None:
        self._publish_cmd(0.0, 0.0)

    def _detect_bottle(self, frame) -> BottleDetection:
        if self.args.mock_yolo:
            return BottleDetection(
                bottle_score=float(self.args.mock_score),
                bbox=(200, 100, 440, 460),
                all_detections=[],
                raw_log="mock",
            )

        self._ensure_yolo_daemon()

        if frame is None and self.args.image:
            from trash_bottle_yolo import detect_bottle_from_file
            det = detect_bottle_from_file(Path(self.args.image), verbose=self.args.verbose_yolo)
        else:
            det = detect_bottle_from_frame(
                frame, infer_timeout_sec=self._yolo_infer_timeout
            )

        h_ratio = det.bbox_h_ratio(self.args.height)
        self.get_logger().info(
            f"YOLO bottle score={det.bottle_score:.3f}  bbox={det.bbox}  "
            f"h_ratio={h_ratio:.2f}  backend={det.backend}  latency={det.latency_ms:.0f}ms"
        )
        return det

    def _yaw_error_to_spin0_deg(self) -> float:
        if self._current_yaw is None or self._spin_yaw0 is None:
            return 0.0
        return math.degrees(normalize_delta(self._spin_yaw0 - self._current_yaw))

    def _begin_recheck(self) -> None:
        self.phase = Phase.RECHECK
        self._recheck_after_mono = time.monotonic() + self._recheck_settle_sec
        self._publish_state()
        self.get_logger().info(
            f"航向就绪，{self._recheck_settle_sec:.2f}s 后复检"
        )

    def _start_realign(self) -> None:
        err = self._yaw_error_to_spin0_deg()
        if abs(err) <= self._realign_skip_deg:
            self.get_logger().info(
                f"360°后航向偏差 {err:+.1f}° ≤ {self._realign_skip_deg}°，跳过回正"
            )
            self._begin_recheck()
            return
        cfg = ImuTurnConfig(
            angle_deg=err,
            angular_speed=self._realign_template.angular_speed,
            tolerance_deg=self._realign_template.tolerance_deg,
            coast_deg=self._realign_template.coast_deg,
            slowdown_deg=self._realign_template.slowdown_deg,
            min_slowdown_ratio=self._realign_template.min_slowdown_ratio,
            settle_gz_deg=self._realign_template.settle_gz_deg,
            stop_publish_sec=self._realign_template.stop_publish_sec,
            settle_timeout_sec=self._realign_template.settle_timeout_sec,
            max_duration_sec=self._realign_template.max_duration_sec,
            mode="imu_yaw",
        )
        self.turn_state = ImuTurnState(cfg)
        self.turn_state.start_mono = time.monotonic()
        self.phase = Phase.REALIGN_YAW
        self._publish_state()
        self._last_spin_log_mono = time.monotonic()
        self.get_logger().warn(
            f"360°后 IMU 回正：转 {err:+.1f}° → 对齐转圈前航向 "
            f"(当前偏差 {err:+.1f}°，跳过阈值 {self._realign_skip_deg}°)"
        )

    def _start_spin(self) -> None:
        if not self.args.dry_run and not self.args.mock_yolo:
            if self._imu_count == 0 and not self._wait_imu_ready(5.0):
                topic = getattr(self, "_imu_topic", "/imu")
                self.get_logger().error(
                    f"无法转圈：{topic} 无数据（已等 5s）。"
                    "请确认 T1 run_chassis.sh 在运行；T1 重启后须一起重启 T3"
                )
                return
        if self._current_yaw is not None:
            self._spin_yaw0 = self._current_yaw
            self.get_logger().info(
                f"记录转圈前航向 θ0={math.degrees(self._spin_yaw0):+.1f}°"
            )
        self.turn_state = ImuTurnState(self.turn_template)
        if self.turn_template.mode == "gz_integrate" and self.cfg["spin"].get(
            "gyro_bias_subtract", True
        ):
            bias = self._estimate_gyro_bias()
            self.turn_state.cfg.gyro_bias = bias
            self.get_logger().info(
                f"gz 零偏补偿 {math.degrees(bias):+.2f}°/s "
                f"(n={len(self._gz_bias_samples)})"
            )
        self.turn_state.start_mono = time.monotonic()
        self.phase = Phase.SPIN_360
        self._publish_state()
        self._last_spin_log_mono = time.monotonic()
        self.get_logger().info(
            f"开始 IMU 原地转 {self.turn_template.angle_deg}° "
            f"(mode={self.turn_template.mode}, 第 {self.spin_loops + 1} 圈)"
        )

    def _control_tick(self) -> None:
        if self.phase == Phase.DETOUR:
            return
        if self.phase in (Phase.SPIN_360, Phase.REALIGN_YAW):
            self._spin_tick()
            return

        if self.phase in (Phase.WARMUP, Phase.CRUISE_FWD) and not self._yolo_ready_to_cruise():
            self._publish_cmd(0.0, 0.0)
            return

        if self.phase == Phase.RESUME_FWD:
            if not self._yolo_ready_to_cruise():
                return
            lx = float(self.cfg["resume"]["cruise_linear_x"])
            self._publish_cmd(lx, 0.0)
            self.get_logger().info(f"恢复前进 linear.x={lx}")
            self.confirm_streak = 0
            self.phase = Phase.CRUISE_FWD
            self._publish_state()

    def _vision_tick(self) -> None:
        if self.phase in (Phase.DONE, Phase.SPIN_360, Phase.REALIGN_YAW, Phase.DETOUR):
            return
        if self.phase == Phase.RECHECK:
            if time.monotonic() < self._recheck_after_mono:
                return
        if self._busy:
            return

        self._busy = True
        try:
            if self.phase == Phase.RECHECK:
                self._recheck_step()
            else:
                self._vision_step()
        finally:
            self._busy = False

    def _spin_tick(self) -> None:
        if self.turn_state is None:
            return
        now = time.monotonic()
        twist, note = self.turn_state.step(now)
        if note:
            self.get_logger().info(note)
        elif now - self._last_spin_log_mono >= 1.0 and not self.turn_state.stopping:
            prog = math.degrees(self.turn_state.progress_rad())
            gz = math.degrees(self.turn_state.last_gz)
            label = "回正中" if self.phase == Phase.REALIGN_YAW else "转圈中"
            self.get_logger().info(
                f"{label} {prog:+.1f}/{self.turn_state.cfg.angle_deg:.0f}°  "
                f"gz={gz:+.1f}°/s  mode={self.turn_state.cfg.mode}"
            )
            self._last_spin_log_mono = now
        self._publish_cmd(twist.linear.x, twist.angular.z)

        if not self.turn_state.done:
            return

        self._stop()
        self.turn_state = None

        if self.phase == Phase.REALIGN_YAW:
            err = self._yaw_error_to_spin0_deg()
            self.get_logger().info(
                f"回正完成，剩余航向偏差 {err:+.1f}°"
            )
            self._begin_recheck()
            return

        self.spin_loops += 1
        done_msg = Bool()
        done_msg.data = True
        self.spin_done_pub.publish(done_msg)
        if self._realign_enabled and self._spin_yaw0 is not None:
            self._start_realign()
        else:
            self._begin_recheck()
        self.get_logger().info("360° 转完")

    def _recheck_step(self) -> None:
        self._stop()
        t0 = time.monotonic()
        det = None
        cap_ms = 0.0
        for attempt in range(max(1, self._recheck_capture_retries)):
            t_cap = time.monotonic()
            frame = self.cap.read(timeout_sec=self._recheck_capture_timeout)
            cap_ms = (time.monotonic() - t_cap) * 1000.0
            if frame is None:
                self.get_logger().warn(
                    f"复检采帧失败 attempt={attempt + 1} ({cap_ms:.0f}ms)"
                )
                continue
            det = self._detect_bottle(frame)
            if det.bottle_score > 0.0 and det.bbox is not None:
                break
            self.get_logger().warn(
                f"复检无 bottle attempt={attempt + 1} "
                f"score={det.bottle_score:.3f} h_ratio={det.bbox_h_ratio(self.args.height):.2f} "
                f"({cap_ms:.0f}ms)，重采"
            )

        total_ms = (time.monotonic() - t0) * 1000.0
        if det is None:
            self.get_logger().error(f"复检采帧全部失败（{total_ms:.0f}ms）→ 尝试绕障")
            self._start_detour()
            return

        score = det.bottle_score
        self.get_logger().info(f"复检耗时 cap={cap_ms:.0f}ms total={total_ms:.0f}ms")
        score_msg = Float32()
        score_msg.data = float(score)
        self.bottle_score_pub.publish(score_msg)

        if bottle_triggers(
            det,
            self.cfg,
            recheck=True,
            frame_width=self.args.width,
            frame_height=self.args.height,
        ):
            result = Int8()
            result.data = 1
            self.recheck_result_pub.publish(result)
            why = bottle_trigger_reason(
                det,
                self.cfg,
                recheck=True,
                frame_width=self.args.width,
                frame_height=self.args.height,
            )
            self.get_logger().warn(
                f"复检: bottle 仍在 score={score:.3f} h_ratio={det.bbox_h_ratio(self.args.height):.2f} "
                f"({why}) → 启动绕障"
            )
            self._start_detour()
        else:
            result = Int8()
            result.data = 0
            self.recheck_result_pub.publish(result)
            cleared = Bool()
            cleared.data = True
            self.bottle_cleared_pub.publish(cleared)
            self.get_logger().info(f"复检: bottle 已消失 score={score:.3f} → 恢复前进")
            self._resume_forward()

    def _resume_forward(self) -> None:
        if self._yolo_gate_enabled() and not self._yolo_cruise_ready:
            self._reset_yolo_cruise_gate("绕障/复检后恢复")
            return
        self.phase = Phase.RESUME_FWD
        self._publish_state()

    def _read_cruise_frame(self):
        """取最新帧；流水线模式下跳过已处理帧。"""
        fid = getattr(self.cap, "frame_id", None)
        if fid is not None and fid == self._last_vision_frame_id:
            return None
        frame = None
        if hasattr(self.cap, "read_latest"):
            frame = self.cap.read_latest()
        if frame is None:
            frame = self.cap.read(timeout_sec=2)
        if frame is not None and fid is not None:
            self._last_vision_frame_id = fid
        return frame

    def _vision_step(self) -> None:
        if self.phase == Phase.WARMUP:
            frame = None
            if hasattr(self.cap, "read_latest"):
                frame = self.cap.read_latest()
            if frame is None:
                frame = self.cap.read(timeout_sec=8)
            if frame is None:
                self.get_logger().warn(
                    "warmup 采帧失败 — 请停掉 run_static_test.sh live / run_collect.sh，"
                    "或: fuser -k /dev/video0 后重试"
                )
                return
            self.get_logger().info(
                f"[warmup] capture={self.cap.last_capture_ms:.0f}ms ~{self.cap.estimated_hz:.1f}Hz"
            )
            self.warmup_left -= 1
            if self.warmup_left > 0:
                return
            if self._yolo_gate_enabled() and not self._yolo_cruise_ready:
                self._awaiting_yolo_ready = True
                if self._yolo_probe_step(frame):
                    self.phase = Phase.CRUISE_FWD
                    self._publish_state()
                    self._on_cruise_started()
                return
            self.phase = Phase.CRUISE_FWD
            self._publish_state()
            self._on_cruise_started()
            return

        if self.phase == Phase.CRUISE_FWD:
            if not self._yolo_ready_to_cruise():
                frame = None
                if hasattr(self.cap, "read_latest"):
                    frame = self.cap.read_latest()
                if frame is None:
                    frame = self.cap.read(timeout_sec=2)
                if frame is not None and self._awaiting_yolo_ready:
                    if self._yolo_probe_step(frame):
                        self.phase = Phase.CRUISE_FWD
                        self._publish_state()
                        self._on_cruise_started()
                return
            frame = self._read_cruise_frame()
            if frame is None:
                return

            det = self._detect_bottle(frame)
            self._note_yolo_inference(det)
            score = det.bottle_score
            score_msg = Float32()
            score_msg.data = float(score)
            self.bottle_score_pub.publish(score_msg)

            lx = float(self.cfg["resume"]["cruise_linear_x"])
            if bottle_triggers(
                det,
                self.cfg,
                recheck=False,
                frame_width=self.args.width,
                frame_height=self.args.height,
            ):
                self._update_confirm_streak(det)
                self._stop()
                h_ratio = det.bbox_h_ratio(self.args.height)
                why = bottle_trigger_reason(
                    det,
                    self.cfg,
                    recheck=False,
                    frame_width=self.args.width,
                    frame_height=self.args.height,
                )
                self.get_logger().warn(
                    f"[cruise] bottle score={score:.3f} h_ratio={h_ratio:.2f} "
                    f"({why}) 命中 {self.confirm_streak}/{self.cfg['confirm'].get('frames', 1)}"
                )
                if self._should_trigger_spin(score, h_ratio):
                    det_msg = Bool()
                    det_msg.data = True
                    self.bottle_detected_pub.publish(det_msg)
                    self.get_logger().warn("bottle 确认，停车并开始转圈")
                    self.confirm_streak = 0
                    self._start_spin()
            else:
                self._update_confirm_streak(det)
                if self._yolo_ready_to_cruise():
                    self._publish_cmd(lx, 0.0)
                h_ratio = det.bbox_h_ratio(self.args.height)
                why = bottle_trigger_reason(
                    det,
                    self.cfg,
                    recheck=False,
                    frame_width=self.args.width,
                    frame_height=self.args.height,
                )
                self.get_logger().info(
                    f"[cruise] bottle score={score:.3f} h_ratio={h_ratio:.2f} ({why}) → 前进"
                )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="bottle 捡垃圾：检测 → 转360° → 复检")
    p.add_argument("--config", type=Path, default=CAMERA_ROOT / "config" / "yolo_trash_bottle.yaml")
    p.add_argument("--cmd-vel-topic", default="/cmd_vel")
    p.add_argument("--imu-topic", default="/imu")
    p.add_argument("--camera-device", default="/dev/video0")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--dry-run", action="store_true", help="不发 cmd_vel")
    p.add_argument("--mock-yolo", action="store_true", help="跳过 TROS，用 mock-score")
    p.add_argument("--mock-score", type=float, default=0.68)
    p.add_argument("--image", type=Path, default=None, help="固定图片做 YOLO（调试）")
    p.add_argument("--no-detour", action="store_true", help="复检仍在时不绕障，仅恢复前进")
    p.add_argument("--verbose-yolo", action="store_true")
    return p


def main() -> int:
    args = build_parser().parse_args()
    cfg = load_trash_bottle_config(args.config)

    rclpy.init()
    node = TrashBottleSpinNode(args, cfg)
    if not args.mock_yolo:
        node.prepare_yolo_daemon()
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor()
    node.set_executor(executor)
    executor.add_node(node)
    if not args.dry_run and not args.mock_yolo:
        node.schedule_runtime_watchdogs()
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C，停车")
        try:
            node._stop()
        except Exception:
            pass
    finally:
        node._teardown_detour()
        if node._yolo_daemon is not None:
            node._yolo_daemon.stop()
            set_daemon(None)
        try:
            if rclpy.ok():
                node.destroy_node()
                rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
