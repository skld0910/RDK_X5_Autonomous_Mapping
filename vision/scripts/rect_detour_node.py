#!/usr/bin/env python3
"""矩形绕障状态机 — 固定三 leg 轨迹 + 可选雷达 sector 微调。

被 vision_behavior_node 预加载为两个实例（bottle / obstacle），通过 pause/activate 切换。
配置：config/rect_detour_*.yaml 中 fixed.leg_dist_m、leg_turn_cmd_deg。

依赖：
  - /scan  → 过障区段侧向/前向距离判据
  - /imu   → 绕障完成后可选 θ0 回正
  - /cmd_vel 发布（DETOUR 阶段由本节点控制，与巡航互斥）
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
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from detour_tracker import DetourTracker  # noqa: E402
from imu_turn import ImuTurnConfig, ImuTurnState, normalize_delta, yaw_from_quat  # noqa: E402
from scan_geometry import (  # noqa: E402
    ObstacleZone,
    ScanMetrics,
    SideSectors,
    classify_obstacle_zone,
    compute_scan_metrics,
)


class Side(enum.Enum):
    LEFT = "left"
    RIGHT = "right"


class Phase(enum.Enum):
    CRUISE = "CRUISE"
    DETECTED = "DETECTED"
    TURN = "TURN"
    TURN_TRIM = "TURN_TRIM"
    CREEP = "CREEP"
    FACE_THETA0 = "FACE_THETA0"
    CALLBACK_FWD = "CALLBACK_FWD"
    ALIGN = "ALIGN"
    POST_DETOUR_SETTLE = "POST_DETOUR_SETTLE"


class RectDetourNode(Node):
    def __init__(
        self, cfg: dict, dry_run: bool = False, *, node_name: str = "rect_detour_node"
    ) -> None:
        super().__init__(node_name)
        self.cfg = cfg
        self.dry_run = dry_run
        self.detour_mode = str(cfg.get("detour_mode", "radar")).lower()
        self.external_trigger_only = bool(cfg.get("external_trigger_only", False))
        self.fixed_cfg = cfg.get("fixed", {})
        self.th = cfg["thresholds"]
        self.mo = cfg["motion"]
        self.sec = cfg["sectors"]
        self.turn_cfg_base = cfg["turn"]
        self.seq = cfg["turn_sequence_deg"]

        topics = cfg["topics"]
        self.cmd_pub = self.create_publisher(Twist, topics["cmd_vel"], 10)
        self.state_pub = self.create_publisher(String, "/rect_detour/state", 10)

        self.create_subscription(LaserScan, topics["scan"], self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, topics["imu"], self._on_imu, 50)
        self.create_subscription(Odometry, topics.get("odom", "/odom"), self._on_odom, 10)

        self.tracker = DetourTracker()
        self.phase = Phase.CRUISE
        self.current_yaw: float | None = None
        self.metrics: ScanMetrics | None = None
        self.side: Side | None = None
        self.turn_index = 0
        self.creep_index = 0
        self.turn_state: ImuTurnState | None = None
        self.turn_target_deg = 0.0
        self.trim_count = 0
        self.creep_start = 0.0
        self.creep_ox = 0.0
        self.creep_oy = 0.0
        self.creep_last_log = 0.0
        self.callback_fwd_start = 0.0
        self.callback_fwd_ox = 0.0
        self.callback_fwd_oy = 0.0
        self.creep_hold_until = 0.0
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_ready = False
        self.hit_streak = 0
        self.scan_stale = True
        self.last_scan_mono = 0.0
        self.imu_warned = False
        self.detour_pending = False
        self.imu_msg_count = 0
        self.odom_msg_count = 0
        self.last_imu_warn_mono = 0.0
        self.last_callback_warn_mono = 0.0
        self.leg_heading_rad: float | None = None
        self.creep_move_logged = False
        self.creep_ref_yaw: float | None = None
        self.creep_drift_recorded = False
        self.align_attempt_count = 0
        self.align_yaw_before: float | None = None
        self.post_detour_align_performed = False
        self.post_align_settle_until = 0.0
        self.post_detour_finish_mono: float | None = None
        self.creep_finish_mono: float | None = None
        self._pre_first_turn_settle_until: float = 0.0
        self._gz_bias_samples: list[float] = []
        self._leg_heading_integrated: float | None = None
        self._last_cmd_wz: float = 0.0
        self._paused = True
        self._creep_done_logged = False
        self.post_exit_creep_active = False
        self.post_exit_creep_ox = 0.0
        self.post_exit_creep_oy = 0.0
        self.post_exit_creep_ref_yaw: float | None = None

        hz = float(self.mo.get("control_hz", 50.0))
        self.create_timer(1.0 / hz, self._control_tick)
        self.get_logger().info(
            f"绕障 v3.3 mode={self.detour_mode} dry_run={dry_run}  control={hz:.0f}Hz  "
            f"ext_trigger={self.external_trigger_only}  "
            f"post_yaw_align={self._post_detour_yaw_align_enabled()}  "
            f"turn_imu={self.turn_cfg_base.get('mode', 'imu_yaw')}  "
            f"D_detect={self.th['D_detect']}m  "
            + (
                f"leg={'/'.join(f'{x:.2f}' for x in self._leg_dist_list())}m  "
                f"turns(L)={'/'.join(f'{self._leg_turn_deg_for_side(i, Side.LEFT):+.0f}°' for i in range(4))}"
                if self._is_fixed_mode()
                else f"creep rm>{self.th.get('creep_side_rm_clear', '?')} "
                f"rl>{self.th.get('creep_side_rl_clear', '?')}"
            )
        )

    def reload_config(self, cfg: dict) -> None:
        """从磁盘重载 YAML（修改 leg_dist_m 后无需重启整个 vision 节点）。"""
        self.cfg = cfg
        self.detour_mode = str(cfg.get("detour_mode", "radar")).lower()
        self.external_trigger_only = bool(cfg.get("external_trigger_only", False))
        self.fixed_cfg = cfg.get("fixed", {})
        self.th = cfg["thresholds"]
        self.mo = cfg["motion"]
        self.sec = cfg["sectors"]
        self.turn_cfg_base = cfg["turn"]
        self.seq = cfg["turn_sequence_deg"]
        self.get_logger().info(
            f"绕障配置已重载 leg={'/'.join(f'{x:.2f}' for x in self._leg_dist_list())}m"
        )

    def _is_fixed_mode(self) -> bool:
        return self.detour_mode == "fixed"

    def _leg_dist_list(self) -> list[float]:
        d = self.fixed_cfg.get("leg_dist_m", [0.25, 0.50, 0.25])
        if isinstance(d, (list, tuple)):
            return [float(x) for x in d]
        v = float(d)
        return [v, v, v]

    def _leg_min_sec(self) -> float:
        return float(self.fixed_cfg.get("leg_min_sec", 2.0))

    def _post_turn_settle_sec(self) -> float:
        return float(self.fixed_cfg.get("post_turn_settle_sec", 1.0))

    def _pre_turn_settle_sec(self) -> float:
        return float(self.fixed_cfg.get("pre_turn_settle_sec", 0.5))

    def _fixed_cfg_indexed(self, key: str, index: int, default: float = 0.0) -> float:
        val = self.fixed_cfg.get(key, default)
        if isinstance(val, (list, tuple)):
            if index < len(val):
                return float(val[index])
            return float(val[-1]) if val else default
        return float(val)

    def _turn_compensation_deg(self) -> float:
        """每段标称 90° 减 15° → 命令 75°；四转均补偿，转弯 IMU 闭环，终点不做角度回调。"""
        return float(self.fixed_cfg.get("turn_compensation_deg", 15.0))

    def _effective_turn_cmd_deg(self) -> float:
        return 90.0 - self._turn_compensation_deg()

    def _nominal_leg_turn_deg(self, turn_index: int) -> float:
        assert self.side is not None
        key = "left" if self.side == Side.LEFT else "right"
        return float(self.seq[key][turn_index])

    def _leg_extra_compensation_deg(self, turn_index: int) -> float:
        extra = self.fixed_cfg.get("leg_turn_extra_compensation_deg", [0, 0, 0, 0])
        if isinstance(extra, (list, tuple)) and turn_index < len(extra):
            return float(extra[turn_index])
        return 0.0

    def _leg_turn_compensation_deg(self, turn_index: int) -> float:
        return self._turn_compensation_deg() + self._leg_extra_compensation_deg(turn_index)

    def _leg_turn_cmd_from_config(self, turn_index: int, side: Side | None = None) -> float | None:
        """配置 leg_turn_cmd_deg 为唯一转角来源（度，含符号）。"""
        raw = self.fixed_cfg.get("leg_turn_cmd_deg")
        if raw is None:
            return None
        use_side = side if side is not None else self.side
        if use_side is None:
            return None
        key = "left" if use_side == Side.LEFT else "right"
        if isinstance(raw, dict):
            seq = raw.get(key)
        elif isinstance(raw, (list, tuple)):
            seq = raw
        else:
            return None
        if not seq or turn_index >= len(seq):
            return None
        return float(seq[turn_index])

    def _leg_turn_deg_for_side(self, turn_index: int, side: Side) -> float:
        explicit = self._leg_turn_cmd_from_config(turn_index, side)
        if explicit is not None:
            return explicit
        nominal = float(self.seq["left" if side == Side.LEFT else "right"][turn_index])
        sign = 1.0 if nominal >= 0.0 else -1.0
        comp = self._leg_turn_compensation_deg(turn_index)
        return sign * (90.0 - comp)

    def _effective_leg_turn_deg(self, turn_index: int) -> float:
        """固定模式：严格按 leg_turn_cmd_deg；未配置时回退 90°-补偿。"""
        explicit = self._leg_turn_cmd_from_config(turn_index)
        if explicit is not None:
            return explicit
        nominal = self._nominal_leg_turn_deg(turn_index)
        sign = 1.0 if nominal >= 0.0 else -1.0
        comp = self._leg_turn_compensation_deg(turn_index)
        return sign * (90.0 - comp)

    def pause(self) -> None:
        """绕障结束或预加载挂起：停止发 cmd_vel，避免与 vision 巡航抢控制权。"""
        self._paused = True
        self.phase = Phase.CRUISE
        self.turn_state = None
        self.detour_pending = False
        if not self.dry_run:
            self.cmd_pub.publish(self._stop())

    def activate(self) -> None:
        self._paused = False

    def _lock_external_theta0(self) -> bool:
        return bool(self.fixed_cfg.get("lock_external_theta0", False)) and self._external_trigger_only()

    def _final_leg_align_theta0(self) -> bool:
        return bool(self.fixed_cfg.get("final_leg_align_theta0", True))

    def _final_leg_align_max_deg(self) -> float:
        return float(self.fixed_cfg.get("final_leg_align_max_deg", 20.0))

    def _creep_yaw_kp(self) -> float:
        return float(self.fixed_cfg.get("creep_yaw_kp", 0.0))

    def _yaw_from_odom(self, msg: Odometry) -> float | None:
        q = msg.pose.pose.orientation
        if abs(q.w) > 1e-6 or abs(q.z) > 1e-6:
            return yaw_from_quat(q.x, q.y, q.z, q.w)
        return None

    def _yaw_ready(self) -> bool:
        return self.current_yaw is not None

    def _sector_tuple(self, key: str, default: tuple[float, float]) -> tuple[float, float]:
        v = self.sec.get(key, list(default))
        return float(v[0]), float(v[1])

    def _on_scan(self, msg: LaserScan) -> None:
        self.last_scan_mono = time.monotonic()
        self.metrics = compute_scan_metrics(
            msg,
            front_half_deg=float(self.sec["front_half_deg"]),
            side_min_deg=float(self.sec["side_min_deg"]),
            side_max_deg=float(self.sec["side_max_deg"]),
            follow_half_deg=float(self.sec["follow_half_deg"]),
            range_min_valid=float(self.th["range_min_valid"]),
            range_max_valid=float(self.th["range_max_valid"]),
            right_upper=self._sector_tuple("right_upper_deg", (-55.0, -20.0)),
            right_mid=self._sector_tuple("right_mid_deg", (-90.0, -55.0)),
            right_lower=self._sector_tuple("right_lower_deg", (-135.0, -90.0)),
            left_upper=self._sector_tuple("left_upper_deg", (20.0, 55.0)),
            left_mid=self._sector_tuple("left_mid_deg", (55.0, 90.0)),
            left_lower=self._sector_tuple("left_lower_deg", (90.0, 135.0)),
        )
        self.scan_stale = False

    def _on_imu(self, msg: Imu) -> None:
        self.imu_msg_count += 1
        q = msg.orientation
        if abs(q.w) > 1e-6 or abs(q.z) > 1e-6:
            self.current_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if self.turn_state is None and self.phase in (Phase.CRUISE, Phase.DETECTED):
            gz = float(msg.angular_velocity.z)
            if abs(gz) < math.radians(8.0):
                self._gz_bias_samples.append(gz)
                if len(self._gz_bias_samples) > 40:
                    self._gz_bias_samples.pop(0)
        if self.turn_state is not None:
            self.turn_state.on_imu(msg)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_msg_count += 1
        self.odom_x = float(msg.pose.pose.position.x)
        self.odom_y = float(msg.pose.pose.position.y)
        self.odom_ready = True
        if self.current_yaw is None:
            yaw = self._yaw_from_odom(msg)
            if yaw is not None:
                self.current_yaw = yaw

    def _warn_imu_missing(self, now: float) -> None:
        if now - self.last_imu_warn_mono < 5.0:
            return
        self.last_imu_warn_mono = now
        imu_topic = self.cfg["topics"]["imu"]
        odom_topic = self.cfg["topics"].get("odom", "/odom")
        self.get_logger().error(
            f"未收到 {imu_topic} / {odom_topic}（imu={self.imu_msg_count} odom={self.odom_msg_count}）— "
            f"请确认 T1 已运行: /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_chassis.sh"
        )

    def _obstacle_on_left(self) -> bool:
        assert self.side is not None
        return self.side == Side.RIGHT

    def _side_sectors(self) -> SideSectors | None:
        if self.metrics is None:
            return None
        return self.metrics.obstacle_side_sectors(self._obstacle_on_left())

    def _side_label(self) -> str:
        s = self._side_sectors()
        if s is None:
            return "scan=n/a"
        return f"ru={s.upper:.2f} rm={s.mid:.2f} rl={s.lower:.2f}"

    def _publish_state(self, extra: str = "") -> None:
        msg = String()
        lat = self.tracker.lateral_error(self.odom_x, self.odom_y)
        yaw_e = (
            self.tracker.yaw_error_deg(self.current_yaw)
            if self.current_yaw is not None
            else 0.0
        )
        msg.data = (
            f"{self.phase.value} side={self.side} turn={self.turn_index} "
            f"creep={self.creep_index} yaw_err={yaw_e:+.1f}° lat={lat:+.2f}m {extra}"
        )
        self.state_pub.publish(msg)

    def _stop(self) -> Twist:
        return Twist()

    def _leg_turn_coast_deg(self, turn_index: int | None = None) -> float:
        idx = self.turn_index if turn_index is None else turn_index
        return self._fixed_cfg_indexed("leg_turn_coast_deg", idx, 0.0)

    def _leg_turn_angular_speed(self, turn_index: int | None = None) -> float | None:
        val = self.fixed_cfg.get("leg_turn_angular_speed")
        if val is None:
            return None
        idx = self.turn_index if turn_index is None else turn_index
        if isinstance(val, (list, tuple)):
            if idx < len(val):
                v = val[idx]
                return None if v is None else float(v)
            return None
        return float(val)

    def _gyro_bias_subtract(self) -> bool:
        return bool(self.turn_cfg_base.get("gyro_bias_subtract", False))

    def _estimate_gyro_bias(self) -> float:
        if not self._gz_bias_samples:
            return 0.0
        bias = sum(self._gz_bias_samples) / len(self._gz_bias_samples)
        # 合理零偏上限 ~5°/s；运动时误采样会直接搞乱转角
        cap = math.radians(5.0)
        return max(-cap, min(cap, bias))

    def _turn_uses_gz_integrate(self) -> bool:
        return str(self.turn_cfg_base.get("mode", "imu_yaw")).lower() == "gz_integrate"

    def _sync_integrated_heading(self, base: float | None = None) -> None:
        if base is not None:
            self._leg_heading_integrated = base
        elif self._leg_heading_integrated is None and self.current_yaw is not None:
            self._leg_heading_integrated = self.current_yaw

    def _apply_turn_gyro_bias(self, state: ImuTurnState) -> None:
        if state.cfg.mode == "gz_integrate" and self._gyro_bias_subtract():
            bias = self._estimate_gyro_bias()
            state.cfg.gyro_bias = bias
            if abs(bias) > 1e-6:
                self.get_logger().info(
                    f"gz 零偏补偿 {math.degrees(bias):+.2f}°/s "
                    f"(n={len(self._gz_bias_samples)}, workplace_qing 同款)"
                )

    def _leg_heading_for_creep(self) -> float | None:
        if self._turn_uses_gz_integrate() and self._leg_heading_integrated is not None:
            return self._leg_heading_integrated
        return self.leg_heading_rad if self.leg_heading_rad is not None else self.current_yaw

    def _make_turn_config(
        self, angle_deg: float, *, fine_align: bool = False, leg_turn: bool = False,
        turn_index: int | None = None,
    ) -> ImuTurnConfig:
        b = self.turn_cfg_base
        coast = float(b["coast_deg"])
        tol = float(b["tolerance_deg"])
        abs_a = abs(angle_deg)
        idx = self.turn_index if turn_index is None else turn_index
        angular_speed = float(b["angular_speed"])
        if leg_turn and self._is_fixed_mode():
            coast = self._leg_turn_coast_deg(idx)
            leg_wz = self._leg_turn_angular_speed(idx)
            if leg_wz is not None:
                angular_speed = leg_wz
        elif fine_align or abs_a <= coast + tol + 0.5:
            coast = 0.0
            tol = min(tol, max(0.4, abs_a * 0.25))
        return ImuTurnConfig(
            angle_deg=angle_deg,
            angular_speed=angular_speed,
            tolerance_deg=tol,
            slowdown_deg=float(b["slowdown_deg"]),
            coast_deg=coast,
            min_slowdown_ratio=float(b["min_slowdown_ratio"]),
            settle_gz_deg=float(b["settle_gz_deg"]),
            stop_publish_sec=float(b["stop_publish_sec"]),
            settle_timeout_sec=float(b["settle_timeout_sec"]),
            max_duration_sec=float(b["max_duration_sec"]),
            mode=str(b.get("mode", "imu_yaw")),
        )

    def _start_turn(self, angle_deg: float, phase: Phase, *, leg_turn: bool = False) -> None:
        self.turn_target_deg = angle_deg
        self.trim_count = 0
        fine = phase == Phase.ALIGN and not leg_turn
        self.turn_state = ImuTurnState(
            cfg=self._make_turn_config(
                angle_deg, fine_align=fine, leg_turn=leg_turn, turn_index=self.turn_index
            )
        )
        self._apply_turn_gyro_bias(self.turn_state)
        self.turn_state.start_mono = time.monotonic()
        mode = self.turn_state.cfg.mode
        self.phase = phase
        tag = "leg转" if leg_turn else phase.value
        self.get_logger().info(
            f"转弯 {angle_deg:+.1f}° phase={tag} leg={self.turn_index} imu={mode}"
        )

    def _cumulative_yaw_after_turn(self, turn_index: int) -> float:
        assert self.tracker.theta0 is not None and self.side is not None
        key = "left" if self.side == Side.LEFT else "right"
        total_deg = sum(float(self.seq[key][i]) for i in range(turn_index + 1))
        return normalize_delta(self.tracker.theta0 + math.radians(total_deg))

    def _log_strict_fixed_plan(self) -> None:
        """启动绕障时打印 yaml 规定的转角/直行距离（唯一来源）。"""
        if not self._is_fixed_mode() or self.side is None:
            return
        dists = self._leg_dist_list()
        turns = [self._leg_turn_deg_for_side(i, self.side) for i in range(4)]
        coasts = [self._leg_turn_coast_deg(i) for i in range(4)]
        self.get_logger().info(
            "=== 固定绕障计划（严格 leg_turn_cmd_deg + leg_dist_m）=== "
            f"side={self.side.value}"
        )
        for i in range(3):
            cnote = f" coast={coasts[i]:.1f}°" if coasts[i] > 0 else ""
            self.get_logger().info(
                f"  第{i + 1}转 {turns[i]:+.1f}°{cnote} → 直行 {dists[i]:.2f}m"
            )
        cnote = f" coast={coasts[3]:.1f}°" if coasts[3] > 0 else ""
        self.get_logger().info(f"  第4转 {turns[3]:+.1f}°{cnote} → 结束")
        self.get_logger().info(
            "（leg_turn_extra_compensation 在已配置 leg_turn_cmd_deg 时不生效）"
        )

    def _start_leg_turn(self, turn_index: int, phase: Phase = Phase.TURN) -> None:
        if not self._yaw_ready():
            self.get_logger().warn("航向未就绪（等待 IMU/odom），暂不转弯")
            return
        if self.tracker.theta0 is None:
            self.tracker.set_origin(self.current_yaw, self.odom_x, self.odom_y)
            self.get_logger().info(
                f"补录 θ0={math.degrees(self.current_yaw):.1f}° "
                f"odom=({self.odom_x:.2f},{self.odom_y:.2f})"
            )
        self.turn_index = turn_index
        if (
            self._is_fixed_mode()
            and turn_index == 0
            and self.current_yaw is not None
            and not self._lock_external_theta0()
        ):
            drift = self.tracker.yaw_error_deg(self.current_yaw)
            if 2.0 < abs(drift) < 45.0:
                self.tracker.set_origin(self.current_yaw, self.odom_x, self.odom_y)
                self.get_logger().warn(
                    f"第1转前刷新 θ0={math.degrees(self.current_yaw):+.1f}° "
                    f"（触发绕障后航向漂移{drift:+.1f}°）"
                )
            elif abs(drift) >= 45.0:
                self.get_logger().warn(
                    f"第1转前 θ0 偏差 {drift:+.1f}° 过大(疑似IMU跳变)，保持 θ0 不刷新"
                )
        if self._is_fixed_mode():
            delta_deg = self._effective_leg_turn_deg(turn_index)
            if turn_index == 3 and self._final_leg_align_theta0() and self.current_yaw is not None:
                yaw_err = self.tracker.yaw_error_deg(self.current_yaw)
                nominal = delta_deg
                align_cap = self._final_leg_align_max_deg()
                delta_deg = max(-align_cap, min(align_cap, yaw_err))
                self.get_logger().info(
                    f"第4转对齐θ0：命令{delta_deg:+.1f}°（名义{nominal:+.1f}° "
                    f"θ0偏差{yaw_err:+.1f}° 上限±{align_cap:.0f}°）"
                )
            human = turn_index + 1
            label = "第4转转正" if turn_index == 3 else f"第{human}转"
            coast = self._leg_turn_coast_deg(turn_index)
            coast_note = f" coast={coast:.1f}°" if coast > 0 else ""
            self.get_logger().info(
                f"相对转弯 {label}(leg={turn_index}) 命令{delta_deg:+.1f}°"
                f"（规定转角，IMU闭环{coast_note}）"
            )
            self._start_turn(delta_deg, Phase.TURN, leg_turn=True)
            return
        target_yaw = self._cumulative_yaw_after_turn(turn_index)
        delta_deg = math.degrees(normalize_delta(target_yaw - self.current_yaw))
        self.get_logger().info(
            f"绝对航向 leg={turn_index} 目标={math.degrees(target_yaw):.1f}° 需转{delta_deg:+.1f}°"
        )
        self._start_turn(delta_deg, phase)

    def _start_turn_trim(self, err_deg: float) -> None:
        self.trim_count += 1
        self.turn_target_deg = err_deg
        self.turn_state = ImuTurnState(cfg=self._make_turn_config(err_deg))
        self._apply_turn_gyro_bias(self.turn_state)
        self.turn_state.start_mono = time.monotonic()
        self.phase = Phase.TURN_TRIM
        self.get_logger().info(f"补转修正 {err_deg:+.1f}° (第 {self.trim_count} 次)")

    def _on_turn_finished(self, now: float) -> None:
        final = self.turn_state.final_deg if self.turn_state else 0.0
        err = final - self.turn_target_deg
        phase_was = self.phase
        if phase_was != Phase.ALIGN:
            self.tracker.record_turn_error(self.turn_target_deg, final)
        self.turn_state = None
        self.hit_streak = 0
        self.get_logger().info(
            f"转弯结束 目标{self.turn_target_deg:+.1f}° 实际{final:+.1f}° 误差{err:+.1f}° "
            f"累计偏差{self.tracker.cumulative_deviation_deg():+.1f}°"
        )

        trim_th = float(self.turn_cfg_base.get("trim_if_error_deg", 99.0))
        trim_max = int(self.turn_cfg_base.get("trim_max_per_turn", 0))

        if (
            phase_was == Phase.TURN
            and trim_max > 0
            and abs(err) > trim_th
            and self.trim_count < trim_max
        ):
            self._start_turn_trim(-err)
            return

        if phase_was in (Phase.TURN, Phase.TURN_TRIM):
            if self._turn_uses_gz_integrate():
                base = (
                    self._leg_heading_integrated
                    if self._leg_heading_integrated is not None
                    else self.tracker.theta0
                    if self.tracker.theta0 is not None
                    else self.current_yaw
                )
                if base is not None:
                    self._leg_heading_integrated = normalize_delta(
                        base + math.radians(final)
                    )
                    self.leg_heading_rad = self._leg_heading_integrated
            elif self.current_yaw is not None:
                self.leg_heading_rad = self.current_yaw
            if self._is_fixed_mode() and self.turn_index >= 3:
                self._fixed_path_done_check()
                return
            self.phase = Phase.CREEP
            self._begin_creep(now)
            return

        if phase_was == Phase.FACE_THETA0:
            self.get_logger().info(
                f"航向已回正 yaw_err={self.tracker.yaw_error_deg(self.current_yaw or 0.0):+.1f}° "
                f"开始沿 θ0 直行修补横向"
            )
            self._start_callback_fwd()
            return

        if phase_was == Phase.ALIGN:
            if self._is_fixed_mode():
                yaw_now = self.tracker.yaw_error_deg(self.current_yaw or 0.0)
                if self.align_yaw_before is not None:
                    self.get_logger().info(
                        f"原地航向修正一轮结束 | 修正前={self.align_yaw_before:+.1f}° "
                        f"当前残差={yaw_now:+.1f}°"
                    )
                self._fixed_path_done_check()
                return
            final_err = abs(self.tracker.yaw_error_deg(self.current_yaw or 0.0))
            align_tol = float(self.turn_cfg_base["align_tolerance_deg"])
            turn_ok = final_err <= align_tol + 2.0
            lat = abs(self.tracker.lateral_error(self.odom_x, self.odom_y))
            lat_tol = float(self.th.get("lateral_tol_m", 0.10))
            if turn_ok and lat <= lat_tol:
                self._finish_detour()
            elif turn_ok:
                self.get_logger().info(f"对齐后横向仍偏差 lat={lat:.2f}m，继续直行修补")
                self._start_callback_fwd()
            else:
                self.get_logger().warn(
                    f"对齐未到位 yaw_err={self.tracker.yaw_error_deg(self.current_yaw or 0.0):+.1f}°，"
                    f"再直行修补后重试"
                )
                self._start_callback_fwd()
            return

    def _startup_drift_check_m(self) -> float:
        return float(self.fixed_cfg.get("startup_drift_check_m", 0.05))

    def _maybe_record_creep_drift(self) -> None:
        """记录起步偏航供日志参考；转角命令不依赖此值，靠 IMU 实时。"""
        if self.creep_drift_recorded or not self._is_fixed_mode():
            return
        if self.creep_ref_yaw is None or self.current_yaw is None:
            return
        if self._creep_distance() < self._startup_drift_check_m():
            return
        drift = math.degrees(normalize_delta(self.current_yaw - self.creep_ref_yaw))
        self.tracker.record_creep_drift(self.creep_index, drift)
        self.creep_drift_recorded = True
        self.get_logger().info(
            f"FIXED #{self.creep_index} 起步偏航 {drift:+.1f}°（仅记录，转角仍按75°+IMU）"
        )

    def _begin_creep(self, now: float) -> None:
        self.creep_start = now
        if self._is_fixed_mode():
            settle = self._post_turn_settle_sec()
        else:
            settle = float(self.mo.get("creep_settle_sec", 0.45))
        self.creep_hold_until = now + settle
        self.creep_ox = self.odom_x
        self.creep_oy = self.odom_y
        self.creep_last_log = now
        self.hit_streak = 0
        self.creep_move_logged = False
        self.creep_drift_recorded = False
        self._creep_done_logged = False
        self.creep_ref_yaw = self._leg_heading_for_creep()
        need = self._creep_min_dist_need()
        if self._is_fixed_mode():
            self.get_logger().info(
                f"FIXED 直行 #{self.creep_index} 静止{settle:.1f}s后直走 "
                f"目标 {need:.2f}m (leg_dist_m[{self.creep_index}]) wz=0"
            )
        else:
            self.get_logger().info(
                f"CREEP #{self.creep_index} 开始（静止{settle:.2f}s后走）"
                f" 需≥{need:.2f}m {self._side_label()}"
            )

    def _creep_min_sec_need(self) -> float:
        if self._is_fixed_mode():
            return self._leg_min_sec()
        secs = self.mo.get("creep_min_sec", 2.0)
        if isinstance(secs, (list, tuple)):
            return float(secs[min(self.creep_index, len(secs) - 1)])
        return float(secs)

    def _creep_min_dist_need(self) -> float:
        if self._is_fixed_mode():
            dists = self._leg_dist_list()
            return dists[min(self.creep_index, len(dists) - 1)]
        dists = self.mo.get("creep_min_dist", [0.18, 0.30, 0.18])
        return float(dists[min(self.creep_index, len(dists) - 1)])

    def _creep_distance(self) -> float:
        return math.hypot(self.odom_x - self.creep_ox, self.odom_y - self.creep_oy)

    def _creep_prereq_met(self, now: float) -> bool:
        if (now - self.creep_start) < self._creep_min_sec_need():
            return False
        if not self.odom_ready:
            return True
        return self._creep_distance() >= self._creep_min_dist_need()

    def _bump_hit(self, cond: bool) -> bool:
        if cond:
            self.hit_streak += 1
        else:
            self.hit_streak = 0
        return self.hit_streak >= int(self.th.get("consecutive_frames", 2))

    def _current_zone(self) -> ObstacleZone:
        assert self.metrics is not None and self.side is not None
        return classify_obstacle_zone(
            self.metrics,
            self._obstacle_on_left(),
            d_detect=float(self.th["D_detect"]),
            d_clear=float(self.th["D_clear"]),
            d_front_open=float(self.th["D_front_open"]),
            d_obstacle_near=float(self.th["D_obstacle_near"]),
            d_obstacle_gone=float(self.th["D_obstacle_gone"]),
            d_lane_clear=float(self.th["D_lane_clear"]),
        )

    def _creep_done(self, now: float) -> bool:
        if not self._creep_prereq_met(now):
            return False

        dist = self._creep_distance()

        if self._is_fixed_mode():
            if self.creep_index >= len(self._leg_dist_list()):
                return False
            done = True
            reason = f"odom={dist:.2f}m≥{self._creep_min_dist_need():.2f}m"
        else:
            assert self.metrics is not None and self.side is not None
            sectors = self._side_sectors()
            assert sectors is not None
            th = self.th
            rm_clear = float(th["creep_side_rm_clear"])
            rl_clear = float(th["creep_side_rl_clear"])

            if self.creep_index in (0, 1):
                done = sectors.side_ready_for_turn(rm_clear, rl_clear)
                reason = (
                    f"rm>{rm_clear} rl>{rl_clear} {self._side_label()} dist={dist:.2f}m"
                )
            elif self.creep_index == 2:
                d_front_ok = self.metrics.d_front > float(th["creep2_d_front_clear"])
                done = d_front_ok
                reason = f"前方={self.metrics.d_front:.2f}>{th['creep2_d_front_clear']} dist={dist:.2f}m"
            else:
                return False

        if not done:
            self._bump_hit(False)
            return False
        if self._bump_hit(True):
            if not self._creep_done_logged:
                self._creep_done_logged = True
                tag = "FIXED" if self._is_fixed_mode() else "CREEP"
                self.get_logger().info(f"{tag} #{self.creep_index} 完成: {reason}")
            return True
        return False

    def _creep_twist_straight(self, now: float) -> Twist:
        """直行段：默认 wz=0；可选 creep_yaw_kp 抑制起步偏航。"""
        t = Twist()
        target = float(self.mo["creep_linear_x"])
        t.angular.z = 0.0
        if self._is_fixed_mode() and now >= self.creep_hold_until:
            ramp_sec = float(self.fixed_cfg.get("creep_ramp_sec", 0.8))
            v0 = float(self.fixed_cfg.get("creep_start_linear_x", 0.02))
            elapsed = now - self.creep_hold_until
            if ramp_sec > 0.0 and elapsed < ramp_sec:
                ratio = elapsed / ramp_sec
                t.linear.x = v0 + (target - v0) * ratio
            else:
                t.linear.x = target
            kp = self._creep_yaw_kp()
            if (
                kp > 0.0
                and self.creep_ref_yaw is not None
                and self.current_yaw is not None
            ):
                err = normalize_delta(self.creep_ref_yaw - self.current_yaw)
                cap = float(self.mo.get("cruise_max_wz", 0.25))
                t.angular.z = max(-cap, min(cap, kp * err))
        else:
            t.linear.x = target
        return t

    def _callback_fwd_twist(self) -> Twist:
        """过障碍前缘后直行：固定模式只修横向，航向留给最终 ALIGN 转弯。"""
        t = Twist()
        t.linear.x = float(self.mo.get("callback_linear_x", 0.05))
        if self.current_yaw is None:
            t.angular.z = 0.0
            return t
        lat_err = self.tracker.lateral_error(self.odom_x, self.odom_y)
        lat_kp = float(self.mo.get("callback_lat_kp", self.mo.get("cruise_lat_kp", 0.30)))
        cap = float(self.mo.get("callback_max_wz", self.mo["cruise_max_wz"] * 1.2))
        if self._is_fixed_mode():
            # 已回正 θ0 方向：只修横向，保持航向
            wz = -lat_kp * lat_err
        else:
            yaw_err = self.tracker.yaw_error_rad(self.current_yaw)
            yaw_kp = float(self.mo.get("callback_yaw_kp", self.mo["cruise_yaw_kp"] * 1.4))
            wz = yaw_kp * yaw_err - lat_kp * lat_err
        t.angular.z = max(-cap, min(cap, wz))
        return t

    def _straight_twist(self, linear_x: float | None = None) -> Twist:
        """纯直线：只发线速度，角速度恒为 0。"""
        t = Twist()
        if linear_x is None:
            linear_x = float(self.mo.get("fixed_cruise_linear_x", self.mo["cruise_linear_x"]))
        t.linear.x = linear_x
        t.angular.z = 0.0
        return t

    def _fixed_straight_cruise(self) -> bool:
        return bool(self.fixed_cfg.get("straight_cruise", True))

    def _creep_imu_yaw_hold(self) -> bool:
        return bool(self.fixed_cfg.get("creep_imu_yaw_hold", False))

    def _cruise_twist(self) -> Twist:
        if self._is_fixed_mode() and self._fixed_straight_cruise():
            return self._straight_twist()
        t = Twist()
        t.linear.x = float(self.mo["cruise_linear_x"])
        if self.current_yaw is None or self.tracker.theta0 is None:
            return t
        yaw_err = self.tracker.yaw_error_rad(self.current_yaw)
        lat_err = self.tracker.lateral_error(self.odom_x, self.odom_y)
        wz = float(self.mo["cruise_yaw_kp"]) * yaw_err - float(self.mo.get("cruise_lat_kp", 0.25)) * lat_err
        cap = float(self.mo["cruise_max_wz"])
        t.angular.z = max(-cap, min(cap, wz))
        return t

    def _callback_fwd_distance(self) -> float:
        return math.hypot(self.odom_x - self.callback_fwd_ox, self.odom_y - self.callback_fwd_oy)

    def _post_detour_exit_creep_m(self) -> float:
        return float(self.fixed_cfg.get("post_detour_exit_creep_m", 0.0))

    def _post_detour_exit_creep_vx(self) -> float:
        return float(
            self.fixed_cfg.get(
                "post_detour_exit_creep_vx",
                self.fixed_cfg.get("creep_start_linear_x", 0.06),
            )
        )

    def _post_exit_creep_distance(self) -> float:
        return math.hypot(self.odom_x - self.post_exit_creep_ox, self.odom_y - self.post_exit_creep_oy)

    def _post_exit_creep_twist(self) -> Twist:
        t = Twist()
        t.linear.x = self._post_detour_exit_creep_vx()
        t.angular.z = 0.0
        if (
            self.tracker.theta0 is not None
            and self.current_yaw is not None
            and self._creep_yaw_kp() > 0.0
        ):
            err = normalize_delta(self.tracker.theta0 - self.current_yaw)
            cap = float(self.mo.get("cruise_max_wz", 0.25))
            t.angular.z = max(-cap, min(cap, self._creep_yaw_kp() * err))
        return t

    def _post_detour_ignore_sec(self) -> float:
        return float(self.fixed_cfg.get("post_detour_ignore_sec", 5.0))

    def _in_post_detour_cruise(self, now: float) -> bool:
        if self.post_detour_finish_mono is None:
            return False
        return (now - self.post_detour_finish_mono) < self._post_detour_ignore_sec()

    def _post_detour_yaw_align_cfg(self) -> dict:
        return dict(self.fixed_cfg.get("post_detour_yaw_align") or {})

    def _post_detour_yaw_align_enabled(self) -> bool:
        p = self._post_detour_yaw_align_cfg()
        if "enabled" in p:
            return bool(p["enabled"])
        return bool(self.fixed_cfg.get("final_yaw_align", False))

    def _align_skip_tolerance_deg(self) -> float:
        p = self._post_detour_yaw_align_cfg()
        if "skip_tolerance_deg" in p:
            return float(p["skip_tolerance_deg"])
        return float(self.turn_cfg_base.get("align_tolerance_deg", 3.0))

    def _align_tolerance_deg(self) -> float:
        p = self._post_detour_yaw_align_cfg()
        turn = p.get("turn") or {}
        if "tolerance_deg" in turn:
            return float(turn["tolerance_deg"])
        return float(self.turn_cfg_base.get("align_tolerance_deg", 3.0))

    def _post_align_settle_sec(self) -> float:
        return float(self._post_detour_yaw_align_cfg().get("settle_sec", 0.5))

    def _min_correction_deg(self) -> float:
        return float(self._post_detour_yaw_align_cfg().get("min_correction_deg", 1.0))

    def _align_max_attempts(self) -> int:
        p = self._post_detour_yaw_align_cfg()
        if "max_attempts" in p:
            return int(p["max_attempts"])
        return int(self.fixed_cfg.get("align_max_attempts", 3))

    def _make_post_detour_align_config(self, angle_deg: float) -> ImuTurnConfig:
        """绕障后原地回正 — IMU 闭环 + coast 惯性补偿（参考 workplace_qing）。"""
        p = self._post_detour_yaw_align_cfg()
        t = p.get("turn") or {}
        return ImuTurnConfig(
            angle_deg=angle_deg,
            angular_speed=float(t.get("angular_speed", 0.38)),
            tolerance_deg=float(t.get("tolerance_deg", 1.5)),
            slowdown_deg=float(t.get("slowdown_deg", 15.0)),
            coast_deg=float(t.get("coast_deg", 4.0)),
            min_slowdown_ratio=float(t.get("min_slowdown_ratio", 0.15)),
            settle_gz_deg=float(t.get("settle_gz_deg", 3.0)),
            stop_publish_sec=float(t.get("stop_publish_sec", 0.8)),
            settle_timeout_sec=float(t.get("settle_timeout_sec", 2.0)),
            max_duration_sec=float(t.get("max_duration_sec", 15.0)),
            mode=str(
                t.get("mode", self.turn_cfg_base.get("mode", "gz_integrate"))
            ),
        )

    def _theta0_vs_current_log(self) -> tuple[float, float, float]:
        yaw_e = self.tracker.yaw_error_deg(self.current_yaw or 0.0)
        theta0_deg = math.degrees(self.tracker.theta0) if self.tracker.theta0 is not None else 0.0
        current_deg = math.degrees(self.current_yaw or 0.0)
        return theta0_deg, current_deg, yaw_e

    def _fixed_path_done_check(self) -> None:
        """第4转完成后：对比绕障前 θ0 与当前 IMU，必要时原地回正再继续直行。"""
        theta0_deg, current_deg, yaw_e = self._theta0_vs_current_log()
        self.get_logger().info(
            f"绕障路径完成 | θ0(绕障前)={theta0_deg:.1f}° 当前IMU={current_deg:.1f}° "
            f"航向偏差={yaw_e:+.1f}° 累计转弯误差={self.tracker.cumulative_deviation_deg():+.1f}°"
        )
        skip_tol = self._align_skip_tolerance_deg()
        if not self._post_detour_yaw_align_enabled():
            if abs(yaw_e) > skip_tol:
                self.get_logger().info(
                    f"绕障后航向回正已关闭，偏差{yaw_e:+.1f}° 直接继续直行"
                )
            self._begin_post_detour_settle()
            return
        if abs(yaw_e) <= skip_tol:
            if self.post_detour_align_performed and self.align_yaw_before is not None:
                self.get_logger().info(
                    f"航向回正完成 | 修正前={self.align_yaw_before:+.1f}° "
                    f"修正后残差={yaw_e:+.1f}° (容差≤{skip_tol:.1f}°)"
                )
            else:
                self.get_logger().info(
                    f"航向偏差{yaw_e:+.1f}° 已在容差内(≤{skip_tol:.1f}°)，无需原地修正"
                )
            self._begin_post_detour_settle()
            return
        max_try = self._align_max_attempts()
        if self.align_attempt_count >= max_try:
            self.get_logger().warn(
                f"航向回正已试{max_try}次 残差仍{yaw_e:+.1f}°，结束绕障继续直行"
            )
            self._begin_post_detour_settle()
            return
        self.get_logger().info(
            f"航向偏差{yaw_e:+.1f}° 超出{skip_tol:.1f}°，启动原地 IMU 回正 "
            f"({self.align_attempt_count + 1}/{max_try})"
        )
        self._start_post_detour_yaw_align()

    def _start_post_detour_yaw_align(self) -> None:
        """绕障终点：按 IMU 实时对比 θ0 的航向偏差原地修正，不做横向修正。"""
        assert self.current_yaw is not None
        theta0_deg, current_deg, yaw_err = self._theta0_vs_current_log()
        skip_tol = self._align_skip_tolerance_deg()
        min_corr = self._min_correction_deg()
        if abs(yaw_err) <= skip_tol:
            self._begin_post_detour_settle()
            return
        if abs(yaw_err) < min_corr:
            self.get_logger().info(
                f"航向偏差|{yaw_err:.2f}|° < 最小修正{min_corr:.1f}°，跳过微调"
            )
            self._begin_post_detour_settle()
            return
        delta = max(-95.0, min(95.0, yaw_err))
        self.align_yaw_before = yaw_err
        self.align_attempt_count += 1
        self.post_detour_align_performed = True
        self.get_logger().info(
            f"原地航向回正：θ0={theta0_deg:.1f}° 当前={current_deg:.1f}° "
            f"需修正{delta:+.1f}° ({self.align_attempt_count}/{self._align_max_attempts()})"
        )
        self.turn_target_deg = delta
        self.trim_count = 0
        self.turn_state = ImuTurnState(
            cfg=self._make_post_detour_align_config(delta)
        )
        self._apply_turn_gyro_bias(self.turn_state)
        self.turn_state.start_mono = time.monotonic()
        self.phase = Phase.ALIGN

    def _begin_post_detour_settle(self) -> None:
        settle = self._post_align_settle_sec()
        _, _, yaw_e = self._theta0_vs_current_log()
        self.turn_state = None
        if settle > 0:
            self.post_align_settle_until = time.monotonic() + settle
            self.phase = Phase.POST_DETOUR_SETTLE
            self.get_logger().info(
                f"绕障航向修正阶段结束 残差={yaw_e:+.1f}°，静止{settle:.1f}s 后恢复直行"
            )
        else:
            self._finish_detour()

    def _start_face_theta0(self) -> None:
        """第三次转弯后：先原地转回 θ0 方向，再直行修横向。"""
        assert self.current_yaw is not None
        yaw_err = self.tracker.yaw_error_deg(self.current_yaw)
        align_tol = float(self.turn_cfg_base["align_tolerance_deg"])
        if abs(yaw_err) <= align_tol + 5.0:
            self._start_callback_fwd()
            return
        delta = max(-95.0, min(95.0, yaw_err))
        self.get_logger().info(
            f"先回正航向：转{delta:+.1f}°（相对 θ0 误差{yaw_err:+.1f}° "
            f"累计偏差{self.tracker.cumulative_deviation_deg():+.1f}°）"
        )
        self._start_turn(delta, Phase.FACE_THETA0)

    def _start_callback_fwd(self) -> None:
        self.phase = Phase.CALLBACK_FWD
        self.callback_fwd_start = time.monotonic()
        self.callback_fwd_ox = self.odom_x
        self.callback_fwd_oy = self.odom_y
        self.get_logger().info(
            f"沿 θ0 直行修补横向 lat={self.tracker.lateral_error(self.odom_x, self.odom_y):+.2f}m "
            f"yaw_err={self.tracker.yaw_error_deg(self.current_yaw or 0.0):+.1f}°"
        )

    def _callback_fwd_done(self, now: float) -> bool:
        lat = abs(self.tracker.lateral_error(self.odom_x, self.odom_y))
        lat_tol = float(self.th.get("lateral_tol_m", 0.10))
        yaw_tol = float(self.turn_cfg_base["align_tolerance_deg"]) + 5.0
        min_sec = float(self.mo.get("callback_fwd_min_sec", 3.0))
        min_dist = float(self.mo.get("callback_fwd_min_dist", 0.25))
        elapsed = now - self.callback_fwd_start
        dist = self._callback_fwd_distance()
        if elapsed < min_sec or dist < min_dist:
            return False
        if not self._is_fixed_mode() and self.metrics.d_front < float(self.th["D_clear"]):
            return False
        yaw_ok = abs(self.tracker.yaw_error_deg(self.current_yaw or 0.0)) <= yaw_tol
        return lat <= lat_tol and yaw_ok

    def _start_final_align(self) -> None:
        """最后左转回 θ0：用当前航向误差（含各 leg 实际转角累积）。"""
        assert self.current_yaw is not None and self.side is not None
        yaw_err = self.tracker.yaw_error_deg(self.current_yaw)
        align_tol = float(self.turn_cfg_base["align_tolerance_deg"])
        lat = self.tracker.lateral_error(self.odom_x, self.odom_y)
        if abs(yaw_err) <= align_tol:
            self._finish_detour()
            return

        cum = self.tracker.cumulative_deviation_deg()
        if self._is_fixed_mode():
            delta = self._leg_turn_deg_for_side(3, self.side)
            self.get_logger().info(
                f"最终回 θ0：转{delta:+.1f}°（航向误差{yaw_err:+.1f}° "
                f"累计偏差{cum:+.1f}° lat={lat:+.3f}m）"
            )
        else:
            nominal = 90.0 if self.side == Side.LEFT else -90.0
            if abs(abs(yaw_err) - 90.0) < 20.0:
                delta = 90.0 if yaw_err > 0 else -90.0
            elif abs(abs(yaw_err) - abs(nominal)) < 20.0:
                delta = nominal
            else:
                delta = max(-95.0, min(95.0, yaw_err))
            self.get_logger().info(
                f"最终对齐 θ0：转{delta:+.1f}°（当前航向误差{yaw_err:+.1f}°）"
            )
        self._start_turn(delta, Phase.ALIGN)

    def _finish_detour(self) -> None:
        yaw_e = self.tracker.yaw_error_deg(self.current_yaw) if self.current_yaw is not None else 0.0
        if self._is_fixed_mode():
            now = time.monotonic()
            self.post_detour_finish_mono = now
            self.align_attempt_count = 0
            self.align_yaw_before = None
            self.post_detour_align_performed = False
            self.post_align_settle_until = 0.0
            self.get_logger().info(
                f"绕障结束 航向偏差={yaw_e:+.1f}° "
                f"累计转弯误差={self.tracker.cumulative_deviation_deg():+.1f}°，恢复直行"
            )
            if self._external_trigger_only():
                self.pause()
            self.phase = Phase.CRUISE
            self.side = None
            self.turn_index = 0
            self.creep_index = 0
            self.turn_state = None
            self.hit_streak = 0
            cruise = self._straight_twist()
            if not self.dry_run:
                self.cmd_pub.publish(cruise)
            done_msg = String()
            done_msg.data = "DONE CRUISE"
            self.state_pub.publish(done_msg)
            return
        lat = self.tracker.lateral_error(self.odom_x, self.odom_y)
        align_tol = float(self.turn_cfg_base["align_tolerance_deg"])
        lat_tol = float(self.th.get("lateral_tol_m", 0.10))
        if abs(yaw_e) > align_tol or abs(lat) > lat_tol:
            self.get_logger().error(
                f"绕障未收敛 yaw_err={yaw_e:+.1f}° lat={lat:+.3f}m，保持 CRUISE 但需人工检查"
            )
        else:
            self.get_logger().info(
                f"=== 绕障完成 yaw_err={yaw_e:+.1f}° lat={lat:+.3f}m "
                f"累计转角误差={self.tracker.turn_error_deg_sum:+.1f}° "
                f"累计偏差={self.tracker.cumulative_deviation_deg():+.1f}° ==="
            )
        self.phase = Phase.CRUISE
        self.side = None
        self.turn_index = 0
        self.creep_index = 0
        self.turn_state = None
        self.hit_streak = 0
        done_msg = String()
        done_msg.data = "DONE CRUISE"
        self.state_pub.publish(done_msg)

    def _external_trigger_only(self) -> bool:
        return self.external_trigger_only

    def _default_detour_side(self) -> Side:
        raw = str(self.fixed_cfg.get("default_side", "left")).lower()
        if raw in ("right", "r"):
            return Side.RIGHT
        return Side.LEFT

    def _choose_side(self) -> Side:
        assert self.metrics is not None
        m = float(self.th["choose_side_margin"])
        dl = float(self.metrics.d_left)
        dr = float(self.metrics.d_right)
        if dl > dr + m:
            chosen = Side.LEFT
        elif dr > dl + m:
            chosen = Side.RIGHT
        else:
            chosen = self._default_detour_side()
        self.get_logger().info(
            f"雷达选边 d_left={dl:.2f}m d_right={dr:.2f}m margin={m:.2f}m "
            f"→ {chosen.value} (平手默认={self._default_detour_side().value})"
        )
        return chosen

    def _turn_angle_for_index(self) -> float:
        key = "left" if self.side == Side.LEFT else "right"
        return float(self.seq[key][self.turn_index])

    def _advance_creep_or_align(self) -> None:
        self.creep_finish_mono = None
        self.creep_index += 1
        if self._is_fixed_mode():
            if self.creep_index <= 3:
                self._start_leg_turn(self.creep_index)
            return
        if self.creep_index >= 3:
            self._start_callback_fwd()
        else:
            self._start_leg_turn(self.creep_index, Phase.TURN)

    def _maybe_log_creep(self, now: float) -> None:
        if now - self.creep_last_log < 1.5:
            return
        self.creep_last_log = now
        self.get_logger().info(
            f"CREEP #{self.creep_index} dist={self._creep_distance():.2f}/"
            f"{self._creep_min_dist_need():.2f}m"
            + (f" {self._side_label()}" if not self._is_fixed_mode() else "")
        )

    def force_begin_detour(
        self, side: Side | None = None, theta0: float | None = None
    ) -> None:
        """外部触发绕障（如 bottle 转圈复检后仍在）— 跳过 CRUISE 雷达检测。"""
        self.hit_streak = 0
        self.phase = Phase.DETECTED
        self.detour_pending = True
        self.post_detour_finish_mono = None
        if side is not None:
            self.side = side
        else:
            self.side = None
        if theta0 is not None:
            self.tracker.set_origin(theta0, self.odom_x, self.odom_y)
            self.get_logger().info(
                f"外部绕障使用指定 θ0={math.degrees(theta0):+.1f}° "
                f"odom=({self.odom_x:.2f},{self.odom_y:.2f})"
            )
        self.get_logger().warn(
            "外部触发绕障，使用当前 rect_detour 参数"
        )

    def _scan_blocks_control(self) -> bool:
        """纸盒固定绕障：转弯/直行只依赖 IMU+odom，雷达超时不能掐 cmd_vel。"""
        if not (self.scan_stale or self.metrics is None):
            return False
        if self._is_fixed_mode() and self._external_trigger_only():
            if self.phase in (
                Phase.DETECTED,
                Phase.TURN,
                Phase.TURN_TRIM,
                Phase.ALIGN,
                Phase.CREEP,
                Phase.POST_DETOUR_SETTLE,
            ):
                return False
        return True

    def _control_tick(self) -> None:
        if self._paused:
            return
        if self.last_scan_mono and time.monotonic() - self.last_scan_mono > 0.5:
            self.scan_stale = True
        if self._scan_blocks_control():
            return

        now = time.monotonic()
        twist = Twist()

        if self.phase == Phase.CRUISE:
            if self.tracker.theta0 is None and self.current_yaw is not None:
                self.tracker.set_origin(self.current_yaw, self.odom_x, self.odom_y)
                self.get_logger().info(
                    f"记录 θ0={math.degrees(self.current_yaw):.1f}° 起点 odom=({self.odom_x:.2f},{self.odom_y:.2f})"
                )
            if self._external_trigger_only():
                twist = self._stop()
            else:
                ignore_obstacle = self._is_fixed_mode() and self._in_post_detour_cruise(now)
                if (
                    not ignore_obstacle
                    and self._bump_hit(self.metrics.d_front < float(self.th["D_detect"]))
                ):
                    self.hit_streak = 0
                    self.phase = Phase.DETECTED
                    self.detour_pending = True
                    self.post_detour_finish_mono = None
                    self.get_logger().warn(f"前方障碍 d_front={self.metrics.d_front:.2f}m")
                    twist = self._stop()
                else:
                    twist = self._cruise_twist()

        elif self.phase == Phase.DETECTED:
            if not self.dry_run:
                self.cmd_pub.publish(self._stop())
            if not self._yaw_ready():
                self._warn_imu_missing(now)
                return
            if not (self.detour_pending and self._external_trigger_only()):
                if self.tracker.theta0 is None:
                    self.tracker.set_origin(self.current_yaw, self.odom_x, self.odom_y)
                    self.get_logger().info(
                        f"记录 θ0={math.degrees(self.current_yaw):.1f}° "
                        f"起点 odom=({self.odom_x:.2f},{self.odom_y:.2f})"
                    )
                elif self.current_yaw is not None:
                    self.get_logger().info(
                        f"沿用已有 θ0={math.degrees(self.tracker.theta0):+.1f}° "
                        f"当前 IMU={math.degrees(self.current_yaw):+.1f}°"
                    )
            if self.detour_pending:
                if self.side is None:
                    if self._external_trigger_only():
                        self.side = self._default_detour_side()
                        self.get_logger().info(
                            f"外部触发绕障，使用配置默认 {self.side.value}（不雷达选边）"
                        )
                    else:
                        self.side = self._choose_side()
                else:
                    self.get_logger().info(
                        f"使用指定 {self.side.value} 绕障（跳过雷达选边）"
                    )
                self.turn_index = 0
                self.creep_index = 0
                self.hit_streak = 0
                self.align_attempt_count = 0
                self.align_yaw_before = None
                self.post_detour_align_performed = False
                self.post_align_settle_until = 0.0
                self.post_detour_finish_mono = None
                self.post_exit_creep_active = False
                self._pre_first_turn_settle_until = 0.0
                self.tracker.reset_detour()
                if self._external_trigger_only() and self.current_yaw is not None:
                    old = self.tracker.theta0
                    self.tracker.set_origin(
                        self.current_yaw, self.odom_x, self.odom_y
                    )
                    if old is not None:
                        drift = math.degrees(
                            normalize_delta(old - self.current_yaw)
                        )
                        if abs(drift) > 5.0:
                            self.get_logger().warn(
                                f"外部绕障刷新 θ0={math.degrees(self.current_yaw):+.1f}° "
                                f"(丢弃旧θ0={math.degrees(old):+.1f}° Δ={drift:+.1f}°)"
                            )
                        else:
                            self.get_logger().info(
                                f"外部绕障锁定 θ0={math.degrees(self.current_yaw):+.1f}° "
                                f"(detour IMU)"
                            )
                    else:
                        self.get_logger().info(
                            f"外部绕障锁定 θ0={math.degrees(self.current_yaw):+.1f}° "
                            f"(detour IMU)"
                        )
                self.detour_pending = False
                self._gz_bias_samples.clear()
                self._sync_integrated_heading(self.current_yaw)
                self._log_strict_fixed_plan()
                self.get_logger().info(f"选择 {self.side.value} 绕障 mode={self.detour_mode}")
                pre = self._pre_turn_settle_sec()
                self._pre_first_turn_settle_until = now + pre
                self.get_logger().info(
                    f"绕障静止 {pre:.1f}s 后开始第1转 "
                    f"(IMU={math.degrees(self.current_yaw or 0.0):+.1f}°)"
                )
            elif self._pre_first_turn_settle_until > 0.0:
                if now < self._pre_first_turn_settle_until:
                    if not self.dry_run:
                        self.cmd_pub.publish(self._stop())
                    return
                self._pre_first_turn_settle_until = 0.0
                self._start_leg_turn(0, Phase.TURN)
            return

        elif self.phase == Phase.POST_DETOUR_SETTLE:
            if now < self.post_align_settle_until:
                twist = self._stop()
            elif not self.post_exit_creep_active:
                need = self._post_detour_exit_creep_m()
                if need > 0.0 and self.tracker.theta0 is not None:
                    self.post_exit_creep_active = True
                    self.post_exit_creep_ox = self.odom_x
                    self.post_exit_creep_oy = self.odom_y
                    self.post_exit_creep_ref_yaw = self.tracker.theta0
                    yaw_e = self.tracker.yaw_error_deg(self.current_yaw or 0.0)
                    self.get_logger().info(
                        f"回正后短直走 {need:.2f}m 锁θ0 "
                        f"(残差={yaw_e:+.1f}° vx={self._post_detour_exit_creep_vx():.2f})"
                    )
                    twist = self._stop()
                else:
                    self._finish_detour()
                    return
            elif self._post_exit_creep_distance() >= self._post_detour_exit_creep_m():
                yaw_e = self.tracker.yaw_error_deg(self.current_yaw or 0.0)
                self.get_logger().info(
                    f"回正后短直走完成 dist={self._post_exit_creep_distance():.2f}m "
                    f"残差={yaw_e:+.1f}° → 交还巡航"
                )
                self.post_exit_creep_active = False
                self._finish_detour()
                return
            else:
                twist = self._post_exit_creep_twist()

        elif self.phase in (Phase.TURN, Phase.TURN_TRIM, Phase.ALIGN, Phase.FACE_THETA0):
            if self.turn_state is None:
                return
            twist, log_msg = self.turn_state.step(now)
            if log_msg:
                self.get_logger().info(log_msg)
            if self.turn_state.done:
                self._on_turn_finished(now)
                twist = self._stop()
            if not self.dry_run:
                self.cmd_pub.publish(twist)
            self._publish_state(self._side_label() if self.side else "")
            return

        elif self.phase == Phase.CREEP:
            self._maybe_log_creep(now)
            if not self._is_fixed_mode():
                sectors = self._side_sectors()
                if sectors is not None and sectors.min_all() < float(self.th["D_collision"]):
                    self.get_logger().warn(f"过近暂停 {self._side_label()}")
                    twist = self._stop()
                    if not self.dry_run:
                        self.cmd_pub.publish(twist)
                    return
            if now < self.creep_hold_until:
                twist = self._stop()
            elif now - self.creep_start > float(self.mo["creep_timeout_sec"]):
                tag = "FIXED" if self._is_fixed_mode() else "CREEP"
                self.get_logger().error(f"{tag} #{self.creep_index} 超时 dist={self._creep_distance():.2f}m")
                self.hit_streak = 0
                self._advance_creep_or_align()
                return
            elif self._creep_done(now):
                if self._is_fixed_mode():
                    pre = self._pre_turn_settle_sec()
                    if self.creep_finish_mono is None:
                        self.creep_finish_mono = now
                        self.get_logger().info(
                            f"FIXED #{self.creep_index} 直行到位 "
                            f"dist={self._creep_distance():.2f}m，静止{pre:.1f}s后第{self.creep_index + 1}转"
                        )
                    if now - self.creep_finish_mono < pre:
                        twist = self._stop()
                        if not self.dry_run:
                            self.cmd_pub.publish(twist)
                        return
                self.hit_streak = 0
                self._advance_creep_or_align()
                return
            else:
                twist = self._creep_twist_straight(now)
                if self._is_fixed_mode() and not self.creep_move_logged:
                    self.creep_move_logged = True
                    self.get_logger().info(
                        f"FIXED #{self.creep_index} 起步 vx={twist.linear.x:.3f} "
                        f"wz={twist.angular.z:+.3f} (leg_dist={self._creep_min_dist_need():.2f}m)"
                    )
                self._maybe_record_creep_drift()

        elif self.phase == Phase.CALLBACK_FWD:
            max_sec = float(self.mo.get("callback_lat_max_sec", 12.0))
            collision = float(self.th["D_collision"])
            if self.metrics.d_front < collision:
                if now - self.last_callback_warn_mono >= 3.0:
                    self.last_callback_warn_mono = now
                    self.get_logger().warn(
                        f"直行修补过近 d_front={self.metrics.d_front:.2f}m<{collision}m，紧急暂停"
                    )
                twist = self._stop()
            elif now - self.callback_fwd_start > max_sec:
                if self._is_fixed_mode():
                    self._fixed_path_done_check()
                else:
                    lat = abs(self.tracker.lateral_error(self.odom_x, self.odom_y))
                    self.get_logger().info(
                        f"直行修补超时 lat={lat:.2f}m dist={self._callback_fwd_distance():.2f}m，开始回 θ0"
                    )
                    self._start_final_align()
                return
            elif self._callback_fwd_done(now):
                if self._is_fixed_mode():
                    self._fixed_path_done_check()
                    return
                lat = abs(self.tracker.lateral_error(self.odom_x, self.odom_y))
                yaw_e = self.tracker.yaw_error_deg(self.current_yaw or 0.0)
                align_tol = float(self.turn_cfg_base["align_tolerance_deg"])
                if abs(yaw_e) <= align_tol and lat <= float(self.th.get("lateral_tol_m", 0.08)):
                    self._finish_detour()
                    return
                self.get_logger().info(
                    f"直行修补完成 lat={lat:.2f}m yaw_err={yaw_e:+.1f}°，微调 θ0"
                )
                self._start_final_align()
                return
            else:
                twist = self._callback_fwd_twist()

        if not self.dry_run:
            self.cmd_pub.publish(twist)
        self._last_cmd_wz = float(twist.angular.z)
        extra = self._side_label() if self.side else ""
        self._publish_state(
            f"d_front={self.metrics.d_front:.2f} {extra}"
        )


def load_config(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser(description="矩形障碍折线绕障 v2")
    parser.add_argument("--config", type=Path, default=CAMERA_ROOT / "config" / "rect_detour.yaml")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = RectDetourNode(load_config(args.config), dry_run=args.dry_run)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not args.dry_run:
            try:
                for _ in range(8):
                    node.cmd_pub.publish(Twist())
                    time.sleep(0.05)
            except Exception:
                pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
