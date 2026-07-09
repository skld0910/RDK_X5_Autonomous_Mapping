#!/usr/bin/env python3
"""统一视觉行为节点 — bottle 转圈 + 纸盒/bottle 矩形绕障。

继承 TrashBottleSpinNode（bottle 基类 FSM），扩展：
  - 同一帧并行检测 bottle + 纸盒（vision_detect.detect_frame）
  - 参考图兜底（obstacle_ref_match / bottle 参考库）
  - 双绕障节点池：rect_detour_bottle / rect_detour_obstacle 预加载，切换时不 destroy
  - 订阅 /scan 供绕障与可选雷达门控

Phase 概览见 docs/代码导读.md §6.4。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int8, String

CAMERA_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(SCRIPTS_ROOT))

from capture_util import blur_score  # noqa: E402
from imu_turn import normalize_delta  # noqa: E402
from obstacle_yolo import load_obstacle_config, mapped_class_names, obstacle_zone_summary  # noqa: E402
from obstacle_ref_match import AsyncRefMatcher, ObstacleRefMatcher, RefMatchResult  # noqa: E402
from trash_bottle_spin_node import Phase, TrashBottleSpinNode, build_parser as bottle_parser  # noqa: E402
from trash_bottle_yolo import (  # noqa: E402
    bottle_trigger_reason,
    bottle_triggers,
    bottle_zone_summary,
    effective_bottle_thresh,
    load_trash_bottle_config,
    mapped_bottle_classes,
    set_daemon,
)
from yolo_bpu_daemon import YoloBpuDaemon  # noqa: E402
from vision_detect import (  # noqa: E402
    detect_frame,
    effective_obstacle_thresh,
    format_cruise_trace,
    format_top_detections,
    load_vision_behaviors_config,
    obstacle_ref_may_trigger,
    obstacle_trigger_reason,
    obstacle_triggers,
    update_obstacle_streak,
)
from yolo_test_frame_sink import DEFAULT_DIR as YOLO_TEST_FRAME_DIR  # noqa: E402
from tros_render_archive import TrosRenderArchive  # noqa: E402
from radar_trigger import (  # noqa: E402
    RadarTriggerConfig,
    check_radar_trigger,
    load_radar_trigger_config,
    metrics_from_scan,
    scan_is_stale,
)
from scan_geometry import ScanMetrics  # noqa: E402

try:
    from rect_detour_node import RectDetourNode, Side, load_config as load_detour_config  # noqa: E402
except ImportError:
    RectDetourNode = None  # type: ignore
    Side = None  # type: ignore
    load_detour_config = None  # type: ignore


@dataclass
class _CruiseCandidate:
    kind: str
    strength: float
    label: str


class VisionBehaviorNode(TrashBottleSpinNode):
    """bottle：停→转360°→复检→绕障；纸盒：停→固定距离左绕。"""

    def __init__(
        self,
        args: argparse.Namespace,
        bottle_cfg: dict,
        master_cfg: dict,
        obstacle_cfg: dict,
    ) -> None:
        self.master_cfg = master_cfg
        self.obstacle_cfg = obstacle_cfg
        beh = master_cfg.get("behaviors", {})
        self._bottle_enabled = bool(beh.get("bottle", {}).get("enabled", True))
        self._obstacle_enabled = bool(beh.get("obstacle", {}).get("enabled", True))
        self._priority = list(master_cfg.get("priority", ["bottle", "obstacle"]))
        self._active_behavior: str | None = None
        self._obstacle_confirm_streak = 0
        self._obstacle_cooldown_until = 0.0
        self._obstacle_suppress_after_sec = float(
            beh.get("obstacle", {}).get("suppress_sec_after_detour", 12.0)
        )
        self._bottle_suppress_after_sec = float(
            beh.get("bottle", {}).get("suppress_sec_after_detour", 12.0)
        )
        self._bottle_cooldown_until = 0.0
        self._radar_cfg: RadarTriggerConfig = load_radar_trigger_config(master_cfg)
        self._scan_metrics: ScanMetrics | None = None
        self._d_front = float("inf")
        self._last_scan_mono = 0.0
        self._obstacle_score_margin = float(
            beh.get("obstacle", {}).get("detection_score_margin", 0.0)
        )
        self._bottle_score_margin = float(
            beh.get("bottle", {}).get("detection_score_margin", 0.0)
        )
        self._detour_reason: str = "bottle"
        self._detour_cfg_path: Path | None = None
        self._detour_loaded_cfg: dict | None = None
        self._detour_pool: dict[str, RectDetourNode] = {}
        self._detour_cfg_by_path: dict[str, dict] = {}
        self._cruise_trace_idx = 0
        self._trace_cruise = not getattr(args, "quiet_cruise", False)
        self._trace_cruise_interval = max(
            1, int(master_cfg.get("cruise_trace_interval", 5))
        )
        self._yolo_frame_dir = YOLO_TEST_FRAME_DIR
        self._yolo_frame_seq = 0
        self._tros_archive: TrosRenderArchive | None = None
        # 视觉确认后锁存，继续前进直到雷达 ≤30cm 再触发行为
        latch = master_cfg.get("visual_latch") or {}
        self._visual_latch_enabled = bool(latch.get("enabled", True))
        if not self._radar_cfg.enabled:
            self._visual_latch_enabled = False
        self._visual_latch_miss_max = int(latch.get("miss_frames", 4))
        self._armed_kind: str | None = None
        self._armed_miss = 0
        self._yolo_infer_timeout = float(
            master_cfg.get("yolo", {}).get("infer_timeout_sec", 0.35)
        )
        self._ref_matcher = AsyncRefMatcher(
            ObstacleRefMatcher(obstacle_cfg, camera_root=CAMERA_ROOT)
        )
        self._bottle_ref_matcher = AsyncRefMatcher(
            ObstacleRefMatcher(bottle_cfg, camera_root=CAMERA_ROOT)
        )
        self._last_ref: RefMatchResult | None = None
        self._last_bottle_ref: RefMatchResult | None = None
        self._ref_confirm_streak = 0
        self._bottle_ref_confirm_streak = 0
        self._parallel_triggers = bool(master_cfg.get("parallel_triggers", True))
        self._blur_warn_score = float(master_cfg.get("blur_warn", {}).get("min_score", 35.0))
        self._blur_warned = False
        self._last_blur_score: float | None = None
        trim_cfg = beh.get("obstacle", {}).get("resume_yaw_trim") or {}
        self._resume_yaw_trim_enabled = bool(trim_cfg.get("enabled", True))
        self._resume_yaw_trim_duration = float(trim_cfg.get("duration_sec", 8.0))
        self._resume_yaw_trim_kp = float(trim_cfg.get("yaw_kp", 0.55))
        self._resume_yaw_trim_max_wz = float(trim_cfg.get("max_wz", 0.35))
        self._resume_yaw_trim_stop_deg = float(trim_cfg.get("stop_when_within_deg", 2.5))
        self._resume_stop_linear_deg = float(trim_cfg.get("stop_linear_above_deg", 10.0))
        self._obstacle_cruise_theta0: float | None = None
        self._resume_yaw_trim_until = 0.0
        self._resume_yaw_trim_armed = False
        self._resume_turn_log_mono = 0.0

        super().__init__(args, bottle_cfg)
        self._init_yolo_gate(master_cfg.get("yolo") or {})

        if getattr(args, "save_yolo_frames", False):
            self._tros_archive = TrosRenderArchive(
                self._yolo_frame_dir,
                max_pending=int(getattr(args, "tros_frame_queue", 4)),
                logger=self.get_logger(),
                before_tros=self._pause_yolo_for_tros,
                after_tros=self._resume_yolo_after_tros,
            )

        self.behavior_pub = self.create_publisher(String, "/vision_behavior/active", 10)
        self.obstacle_detected_pub = self.create_publisher(Bool, "/vision_behavior/obstacle_detected", 10)
        self.obstacle_score_pub = self.create_publisher(Float32, "/vision_behavior/obstacle_score", 10)
        self.radar_front_pub = self.create_publisher(Float32, "/vision_behavior/radar_front_m", 10)
        self.vision_state_pub = self.create_publisher(String, "/vision_behavior/state", 10)

        topics = master_cfg.get("topics", {})
        if not args.dry_run and not args.mock_yolo:
            scan_topic = str(topics.get("scan", "/scan"))
            # ydlidar bridge 发布 BEST_EFFORT；与 rect_detour_node 一致
            self.create_subscription(
                LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
            )
            self._scan_topic_name = scan_topic
        else:
            self._scan_topic_name = str(topics.get("scan", "/scan"))

        ref_log = (
            f"纸盒开≥{self._ref_matcher.min_similarity:.2f}"
            if self._ref_matcher.enabled
            else "纸盒关"
        )
        bot_ref_log = (
            f"bottle开≥{self._bottle_ref_matcher.min_similarity:.2f}"
            if self._bottle_ref_matcher.enabled
            else "bottle关"
        )
        self.get_logger().info(
            f"统一视觉: bottle={'开' if self._bottle_enabled else '关'}  "
            f"纸盒={'开' if self._obstacle_enabled else '关'}  "
            f"巡航vx={self.cfg['resume']['cruise_linear_x']:.2f}m/s  "
            f"vision_hz={self.cfg.get('confirm', {}).get('vision_hz', 1.5)}  "
            f"纸盒映射={'+'.join(mapped_class_names(obstacle_cfg))}  "
            f"bottle映射={'+'.join(mapped_bottle_classes(bottle_cfg))}  "
            f"阈 bottle≥{effective_bottle_thresh(bottle_cfg, score_margin=self._bottle_score_margin):.2f}  "
            f"bottle矩形区={bottle_zone_summary(bottle_cfg)}  "
            f"纸盒矩形区={obstacle_zone_summary(obstacle_cfg)}  "
            f"refrigerator≥{effective_obstacle_thresh('refrigerator', obstacle_cfg, self._obstacle_score_margin):.2f}  "
            f"suitcase≥{effective_obstacle_thresh('suitcase', obstacle_cfg, self._obstacle_score_margin):.2f}  "
            f"vase≥{effective_obstacle_thresh('vase', obstacle_cfg, self._obstacle_score_margin):.2f}  "
            f"min_h≥{(obstacle_cfg.get('position') or {}).get('min_h_ratio', 0)}  "
            f"bottle_min_h≥{(bottle_cfg.get('position') or {}).get('min_h_ratio', 0)}  "
            f"采集={getattr(self.cap, 'backend', '?')}  "
            f"YOLO超时={self._yolo_infer_timeout:.2f}s  "
            f"YOLO门控={'开 probe≥'+str(self._yolo_ready_probe_need)+'帧 min'+str(self._yolo_ready_min_wait_sec)+'s' if self._yolo_gate_enabled() else '关'}  "
            f"激光={self._scan_status_text()}  "
            f"视觉距离门控={'开≤'+f'{self._radar_cfg.trigger_max_m*100:.0f}cm' if self._radar_cfg.enabled else '关(纯视觉触发)'}  "
            f"bottle绕障={self._bottle_detour_config_path()}  "
            f"纸盒绕障={self._obstacle_detour_config_path()}  "
            f"并行触发={'开(无优先级)' if self._parallel_triggers else '关(按priority)'}  "
            f"参考图兜底={ref_log}/{bot_ref_log}  "
            f"YOLO框图={'开(慢)' if self._tros_archive else '关'}  "
            f"巡航追踪日志={'开' if self._trace_cruise else '关(加 --quiet-cruise 关闭)'}"
        )
        self._publish_state()

    def _publish_state(self) -> None:
        super()._publish_state()
        if not hasattr(self, "vision_state_pub"):
            return
        vmsg = String()
        tag = self._active_behavior or "idle"
        vmsg.data = f"{self.phase.value}:{tag}"
        self.vision_state_pub.publish(vmsg)
        amsg = String()
        amsg.data = tag
        self.behavior_pub.publish(amsg)

    def _scan_status_text(self) -> str:
        if self._last_scan_mono <= 0.0:
            if self._scan_topic_ready():
                return f"{getattr(self, '_scan_topic_name', '/scan')}=有(待首帧)"
            return f"{getattr(self, '_scan_topic_name', '/scan')}=无(绕障需终端2雷达)"
        if scan_is_stale(self._last_scan_mono, self._radar_cfg):
            return f"{getattr(self, '_scan_topic_name', '/scan')}=超时"
        d = (
            f" d_front={self._d_front:.2f}m"
            if math.isfinite(self._d_front)
            else " d_front=无回波"
        )
        return f"{getattr(self, '_scan_topic_name', '/scan')}=有{d}"

    def _scan_topic_exists(self) -> bool:
        topic = getattr(self, "_scan_topic_name", "/scan")
        try:
            if self.count_publishers(topic) > 0:
                return True
        except Exception:
            pass
        try:
            return any(n == topic for n, _ in self.get_topic_names_and_types())
        except Exception:
            return False

    def _scan_topic_ready(self) -> bool:
        """绕障可用：本节点近期收过 scan，或 /scan 已有 publisher（rect_detour 会自订阅）。"""
        if self._last_scan_mono > 0.0:
            age = time.monotonic() - self._last_scan_mono
            limit = max(2.0, self._radar_cfg.stale_timeout_sec * 3)
            if age <= limit:
                return True
        if self._scan_topic_exists():
            return True
        return super()._scan_topic_ready()

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_scan_mono = time.monotonic()
        self._scan_metrics = metrics_from_scan(msg, self._radar_cfg)
        self._d_front = float(self._scan_metrics.d_front)
        if not self.args.dry_run:
            dist_msg = Float32()
            dist_msg.data = self._d_front if math.isfinite(self._d_front) else -1.0
            self.radar_front_pub.publish(dist_msg)

    def _radar_gate_ok(self) -> tuple[bool, str]:
        if not self._radar_cfg.enabled:
            return True, "纯视觉(距离门控关)"
        stale = scan_is_stale(self._last_scan_mono, self._radar_cfg)
        return check_radar_trigger(self._d_front, self._radar_cfg, scan_stale=stale)

    def _pause_yolo_for_tros(self) -> bool:
        """TROS 冷启动与 BPU daemon 互斥，渲染前暂停 daemon。"""
        if self.args.mock_yolo or self._yolo_daemon is None:
            return False
        if not self._yolo_daemon.alive:
            return False
        self.get_logger().info("YOLO原厂框图：暂停 BPU daemon，启动 TROS 渲染…")
        try:
            self._yolo_daemon.stop()
        finally:
            self._yolo_daemon = None
            set_daemon(None)
        return True

    def _bottle_mapped_in_frame(self, frame_det, *, min_score: float = 0.15) -> tuple[bool, str]:
        """帧内出现 bottle/cup/wine glass 时，优先视为 bottle 场景，抑制纸盒误触。"""
        names = mapped_bottle_classes(self.cfg)
        hits = [
            (cls, sc)
            for cls, sc, _ in (frame_det.bottle.all_detections or [])
            if cls in names and sc >= min_score
        ]
        if not hits:
            return False, ""
        cls, sc = max(hits, key=lambda x: x[1])
        return True, f"{cls} score={sc:.3f}"

    def _obstacle_on_cooldown(self) -> bool:
        return time.monotonic() < self._obstacle_cooldown_until

    def _resume_yolo_after_tros(self) -> None:
        if self.args.mock_yolo or self._yolo_daemon is not None:
            return
        self._yolo_daemon = YoloBpuDaemon()
        set_daemon(self._yolo_daemon)
        self.get_logger().info("YOLO BPU daemon 已恢复")
        self._reset_yolo_cruise_gate("TROS渲染后重启daemon")

    def _on_cruise_started(self) -> None:
        self.get_logger().info("warmup 完成，开始巡航检测 bottle + 纸盒")

    def _save_yolo_test_frame(self, frame, frame_det, *, tag: str) -> None:
        if getattr(self.args, "no_yolo_frames", False) or self._tros_archive is None:
            return
        self._yolo_frame_seq += 1
        ok = self._tros_archive.submit_bgr(
            frame,
            seq=self._yolo_frame_seq,
            phase=self.phase.value,
            tag=tag,
            latency_ms=frame_det.latency_ms,
        )
        if ok and self._yolo_frame_seq <= 3:
            self.get_logger().info(
                f"YOLO原厂框图 #{self._yolo_frame_seq} 已排队 TROS 渲染 "
                f"(与 detect-tros 同源，约8~15s/张) → {self._yolo_frame_dir}"
            )

    def _obstacle_detour_side(self) -> "Side | None":
        if Side is None:
            return None
        detour = self.master_cfg.get("behaviors", {}).get("obstacle", {}).get("detour", {})
        side = str(detour.get("side", "left")).lower()
        if side in ("left", "l"):
            return Side.LEFT
        if side in ("right", "r"):
            return Side.RIGHT
        return None

    def _bottle_detour_config_path(self) -> Path | None:
        detour = self.master_cfg.get("behaviors", {}).get("bottle", {}).get("detour", {})
        rel = detour.get("config", "config/rect_detour_bottle.yaml")
        path = CAMERA_ROOT / str(rel)
        return path if path.is_file() else None

    def _bottle_detour_side(self) -> "Side | None":
        if Side is None:
            return None
        detour = self.master_cfg.get("behaviors", {}).get("bottle", {}).get("detour", {})
        side = str(detour.get("side", "left")).lower()
        if side in ("left", "l"):
            return Side.LEFT
        if side in ("right", "r"):
            return Side.RIGHT
        return None

    def _bottle_on_cooldown(self) -> bool:
        return time.monotonic() < self._bottle_cooldown_until

    def _obstacle_detour_config_path(self) -> Path | None:
        detour = self.master_cfg.get("behaviors", {}).get("obstacle", {}).get("detour", {})
        rel = detour.get("config", "config/rect_detour_obstacle.yaml")
        path = CAMERA_ROOT / str(rel)
        return path if path.is_file() else None

    @staticmethod
    def _detour_pool_key(cfg_path: Path) -> str:
        return str(cfg_path.resolve())

    @staticmethod
    def _detour_node_name(cfg_path: Path) -> str:
        stem = cfg_path.stem
        if stem.startswith("rect_detour_"):
            stem = stem[len("rect_detour_") :]
        return f"rect_detour_{stem}"

    def _ensure_detour_in_pool(self, cfg_path: Path) -> bool:
        """创建/更新绕障节点并加入 executor（默认 pause，不销毁）。"""
        if RectDetourNode is None or load_detour_config is None:
            self.get_logger().error("rect_detour_node 不可用")
            return False
        cfg_path = cfg_path.resolve()
        key = self._detour_pool_key(cfg_path)
        detour = load_detour_config(cfg_path)
        self._detour_cfg_by_path[key] = detour
        if key in self._detour_pool:
            self._detour_pool[key].reload_config(detour)
            return True
        if self._executor is None:
            self.get_logger().error("executor 未注入")
            return False
        node = RectDetourNode(
            detour,
            dry_run=self.args.dry_run,
            node_name=self._detour_node_name(cfg_path),
        )
        self._executor.add_node(node)
        node.pause()
        self._detour_pool[key] = node
        return True

    def _activate_detour_cfg(self, cfg_path: Path) -> bool:
        """切换至指定绕障配置：暂停其它节点，激活目标（不 destroy）。"""
        if not self._ensure_detour_in_pool(cfg_path):
            return False
        key = self._detour_pool_key(cfg_path)
        detour = load_detour_config(cfg_path)
        self._detour_cfg_by_path[key] = detour
        for pool_key, node in self._detour_pool.items():
            if pool_key != key and hasattr(node, "pause"):
                node.pause()
        self._detour_node = self._detour_pool[key]
        self._detour_cfg_path = cfg_path
        self._detour_loaded_cfg = detour
        self._detour_node.reload_config(detour)
        self._detour_node.activate()
        return True

    @staticmethod
    def _detour_plan_summary(cfg: dict | None) -> tuple[list, list]:
        fixed = (cfg or {}).get("fixed") or {}
        legs = fixed.get("leg_dist_m", [])
        turns = (fixed.get("leg_turn_cmd_deg") or {}).get("left", [])
        return legs, turns

    def _teardown_all_detours(self) -> None:
        for node in self._detour_pool.values():
            try:
                if hasattr(node, "pause"):
                    node.pause()
            except Exception:
                pass
            try:
                if self._executor is not None:
                    self._executor.remove_node(node)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass
        self._detour_pool.clear()
        self._detour_cfg_by_path.clear()
        self._detour_node = None
        self._detour_cfg_path = None
        self._detour_loaded_cfg = None

    def _abort_obstacle_detour(self, reason: str) -> None:
        self.get_logger().error(reason)
        self._active_behavior = None
        self._detour_reason = "bottle"
        self.phase = Phase.CRUISE_FWD
        self._publish_state()

    def preload_detour_nodes(self) -> None:
        """启动时预加载绕障节点，避免首次触发前长时间空档。"""
        self.preload_bottle_detour()
        self.preload_obstacle_detour()

    def preload_bottle_detour(self) -> None:
        if not self._bottle_enabled or self.args.no_detour:
            return
        detour_cfg = self.master_cfg.get("behaviors", {}).get("bottle", {}).get("detour", {})
        if not detour_cfg.get("enabled", True):
            return
        if not self._scan_topic_ready():
            self.get_logger().warn("bottle 绕障预加载跳过：无 /scan")
            return
        cfg_path = self._bottle_detour_config_path()
        if cfg_path is None:
            return
        if self._ensure_detour_in_pool(cfg_path):
            self.get_logger().info(f"bottle 绕障节点已预加载 ({cfg_path.name})，触发零延迟")

    def preload_obstacle_detour(self) -> None:
        if not self._obstacle_enabled or self.args.no_detour:
            return
        detour_cfg = self.master_cfg.get("behaviors", {}).get("obstacle", {}).get("detour", {})
        if not detour_cfg.get("enabled", True):
            return
        if not self._scan_topic_ready():
            self.get_logger().warn("纸盒绕障预加载跳过：无 /scan")
            return
        cfg_path = self._obstacle_detour_config_path()
        if cfg_path is None:
            return
        if self._ensure_detour_in_pool(cfg_path):
            self.get_logger().info(f"纸盒绕障节点已预加载 ({cfg_path.name})，触发零延迟")

    def _on_imu(self, msg: Imu) -> None:
        super()._on_imu(msg)

    def _ref_fallback_threshold(
        self,
        cfg: dict,
        *,
        yolo_miss: bool,
        blur_score: float | None,
    ) -> tuple[float, str]:
        ref_cfg = cfg.get("ref_match") or {}
        normal = float(ref_cfg.get("min_similarity", 0.85))
        close = float(ref_cfg.get("min_similarity_close", normal))
        blur_max = float(ref_cfg.get("close_blur_max", 0.0))
        if blur_max > 0 and yolo_miss and blur_score is not None and blur_score < blur_max:
            return close, "贴脸/失焦"
        return normal, ""

    def _obstacle_ref_fallback_threshold(
        self, frame_det, blur_score: float | None
    ) -> tuple[float, str]:
        yolo_miss = frame_det.obstacle is None
        return self._ref_fallback_threshold(
            self.obstacle_cfg, yolo_miss=yolo_miss, blur_score=blur_score
        )

    def _bottle_ref_fallback_threshold(
        self, det, blur_score: float | None
    ) -> tuple[float, str]:
        yolo_miss = det.bottle_score <= 0.0 or det.bbox is None
        return self._ref_fallback_threshold(
            self.cfg, yolo_miss=yolo_miss, blur_score=blur_score
        )

    def _teardown_detour(self, *, destroy: bool = False) -> None:
        if destroy:
            self._teardown_all_detours()
            return
        if self._detour_node is not None and hasattr(self._detour_node, "pause"):
            self._detour_node.pause()
            return
        super()._teardown_detour()

    def _obstacle_yaw_error_deg(self) -> float:
        if self._obstacle_cruise_theta0 is None or self._current_yaw is None:
            return 0.0
        return math.degrees(
            normalize_delta(self._obstacle_cruise_theta0 - self._current_yaw)
        )

    def _disarm_resume_yaw_trim(self, reason: str) -> None:
        if not self._resume_yaw_trim_armed:
            return
        self._resume_yaw_trim_armed = False
        self._resume_yaw_trim_until = 0.0
        err = self._obstacle_yaw_error_deg()
        self.get_logger().info(
            f"直线航向保持结束({reason}) 残差={err:+.1f}° → 纯直线(wz=0)"
        )

    def _arm_obstacle_resume_yaw_trim(self) -> None:
        if not self._resume_yaw_trim_enabled or self._obstacle_cruise_theta0 is None:
            return
        self._resume_yaw_trim_until = (
            time.monotonic() + self._resume_yaw_trim_duration
        )
        self._resume_yaw_trim_armed = True
        self._resume_turn_log_mono = 0.0
        err = self._obstacle_yaw_error_deg()
        self.get_logger().info(
            f"纸盒绕障后直线航向保持：θ0={math.degrees(self._obstacle_cruise_theta0):+.1f}° "
            f"当前偏差={err:+.1f}° 限时≤{self._resume_yaw_trim_duration:.1f}s "
            f"(kp={self._resume_yaw_trim_kp:.2f}，小偏差边走边修)"
        )

    def _cruise_cmd_with_yaw_trim(self, lx: float) -> tuple[float, float]:
        if not self._resume_yaw_trim_armed:
            return lx, 0.0
        now = time.monotonic()
        if now >= self._resume_yaw_trim_until:
            self._disarm_resume_yaw_trim("超时")
            return lx, 0.0
        err = self._obstacle_yaw_error_deg()
        if abs(err) <= self._resume_yaw_trim_stop_deg:
            self._disarm_resume_yaw_trim(
                f"已回正(残差≤{self._resume_yaw_trim_stop_deg:.1f}°)"
            )
            return lx, 0.0
        wz = self._resume_yaw_trim_kp * math.radians(err)
        wz = max(-self._resume_yaw_trim_max_wz, min(self._resume_yaw_trim_max_wz, wz))
        out_lx = lx
        if abs(err) > self._resume_stop_linear_deg:
            out_lx = 0.0
        if now - self._resume_turn_log_mono >= 1.0:
            self._resume_turn_log_mono = now
            mode = "原地回正" if out_lx == 0.0 else "边走边回正"
            self.get_logger().info(
                f"巡航{mode} 偏差={err:+.1f}° wz={wz:+.3f}rad/s vx={out_lx:.2f}"
            )
        return out_lx, wz

    def _obstacle_trigger_blocked(self) -> bool:
        if self.phase != Phase.CRUISE_FWD:
            return True
        if self._resume_yaw_trim_armed:
            return True
        if self._active_behavior is not None:
            return True
        return False

    def _control_tick(self) -> None:
        if self.phase == Phase.DETOUR:
            if self._detour_node is None:
                self._publish_cmd(0.0, 0.0)
            return
        if not self._yolo_ready_to_cruise() and self.phase in (
            Phase.WARMUP,
            Phase.CRUISE_FWD,
            Phase.RESUME_FWD,
        ):
            self._publish_cmd(0.0, 0.0)
            if self.phase in (Phase.WARMUP, Phase.CRUISE_FWD):
                return
        if self._resume_yaw_trim_armed and self.phase == Phase.CRUISE_FWD:
            lx = float(self.cfg["resume"]["cruise_linear_x"])
            out_lx, wz = self._cruise_cmd_with_yaw_trim(lx)
            self._publish_cmd(out_lx, wz)
            return
        if self.phase == Phase.CRUISE_FWD and self._active_behavior is None:
            lx = float(self.cfg["resume"]["cruise_linear_x"])
            self._publish_cmd(lx, 0.0)
            return
        if self.phase == Phase.RESUME_FWD and self._resume_yaw_trim_armed:
            lx = float(self.cfg["resume"]["cruise_linear_x"])
            out_lx, wz = self._cruise_cmd_with_yaw_trim(lx)
            self._publish_cmd(out_lx, wz)
            self.get_logger().info(
                f"恢复前进 linear.x={lx} wz={wz:+.3f} (绕障后航向微调)"
            )
            self.confirm_streak = 0
            self.phase = Phase.CRUISE_FWD
            self._publish_state()
            return
        super()._control_tick()

    def _start_obstacle_detour(self) -> None:
        if self._obstacle_trigger_blocked():
            self.get_logger().warn(
                f"纸盒触发忽略 phase={self.phase.value} "
                f"回正中={self._resume_yaw_trim_armed}"
            )
            return
        self._detour_reason = "obstacle"
        self._active_behavior = "obstacle"
        self._stop()
        self.phase = Phase.DETOUR
        self._publish_state()

        detour_cfg = self.master_cfg.get("behaviors", {}).get("obstacle", {}).get("detour", {})
        if self.args.no_detour or not detour_cfg.get("enabled", True):
            self.get_logger().warn("纸盒绕障未启用，恢复前进")
            self._abort_obstacle_detour("纸盒绕障未启用")
            return
        if RectDetourNode is None or load_detour_config is None:
            self._abort_obstacle_detour("rect_detour_node 不可用")
            return
        if not self._scan_topic_ready():
            self._abort_obstacle_detour(
                f"无 {getattr(self, '_scan_topic_name', '/scan')}，"
                "纸盒绕障需要雷达（请先终端2: run_ydlidar_sdk.sh）"
            )
            return

        cfg_path = self._obstacle_detour_config_path()
        if cfg_path is None:
            self._abort_obstacle_detour("纸盒绕障配置不存在")
            return

        if not self._activate_detour_cfg(cfg_path):
            self._abort_obstacle_detour("纸盒绕障节点初始化失败")
            return

        side = self._obstacle_detour_side()
        # θ0 由 rect_detour 停稳后用自身 IMU 锁定（vision IMU 可能与 detour 不同步）
        self._detour_node.force_begin_detour(side=side, theta0=None)
        self._publish_state()
        legs, turns = self._detour_plan_summary(self._detour_loaded_cfg)
        self.get_logger().warn(
            f"纸盒确认 → 启动绕障 ({cfg_path.name}) side={side.value if side else 'left'} "
            f"leg_dist={legs} leg_turn_deg(left)={turns}"
        )

    def _start_detour(self) -> None:
        self._detour_reason = "bottle"
        self._active_behavior = "bottle"
        self._stop()
        self.phase = Phase.DETOUR
        self._publish_state()

        detour_cfg = self.master_cfg.get("behaviors", {}).get("bottle", {}).get("detour", {})
        if self.args.no_detour or not detour_cfg.get("enabled", True):
            self.get_logger().warn("bottle 绕障未启用，恢复前进")
            self._active_behavior = None
            self._resume_forward()
            return
        if RectDetourNode is None or load_detour_config is None:
            self.get_logger().error("rect_detour_node 不可用，恢复前进")
            self._active_behavior = None
            self._resume_forward()
            return
        if not self._scan_topic_ready():
            self.get_logger().error(
                f"无 {getattr(self, '_scan_topic_name', '/scan')} publisher，"
                "bottle 绕障需要雷达（请先终端2: run_ydlidar_sdk.sh；"
                "若雷达已开，多为 QoS/订阅未连上，请重启 T3）"
            )
            self._active_behavior = None
            self._resume_forward()
            return
        cfg_path = self._bottle_detour_config_path()
        if cfg_path is None:
            self.get_logger().error("bottle 绕障配置不存在")
            self._active_behavior = None
            self._resume_forward()
            return
        if not self._activate_detour_cfg(cfg_path):
            self.get_logger().error("bottle 绕障节点初始化失败")
            self._active_behavior = None
            self._resume_forward()
            return

        side = self._bottle_detour_side()
        # θ0 由 rect_detour 停稳后用自身 IMU 锁定（与纸盒绕障一致）
        self._detour_node.force_begin_detour(side=side, theta0=None)
        legs, turns = self._detour_plan_summary(self._detour_loaded_cfg)
        self.get_logger().warn(
            f"bottle 复检仍在 → 启动绕障 ({cfg_path.name}) "
            f"side={side.value if side else 'left'} leg_dist={legs} leg_turn_deg(left)={turns}"
        )

    def _recheck_step(self) -> None:
        """360° 后复检：YOLO 优先，参考图 sim≥阈值则仍视为 bottle 在 → 绕障。"""
        self._stop()
        t0 = time.monotonic()
        det = None
        ref: RefMatchResult | None = None
        frame = None
        cap_ms = 0.0
        retries = max(1, self._recheck_capture_retries)

        for attempt in range(retries):
            t_cap = time.monotonic()
            frame = self.cap.read(timeout_sec=self._recheck_capture_timeout)
            cap_ms = (time.monotonic() - t_cap) * 1000.0
            if frame is None:
                self.get_logger().warn(
                    f"复检采帧失败 attempt={attempt + 1} ({cap_ms:.0f}ms)"
                )
                continue

            if self._bottle_ref_matcher.enabled:
                ref = self._bottle_ref_matcher.match(frame)
            else:
                ref = None

            det = self._detect_bottle(frame)
            fallback_min, _ = self._bottle_ref_fallback_threshold(
                det, self._last_blur_score
            )
            yolo_hit = det.bottle_score > 0.0 and det.bbox is not None
            ref_hit = ref is not None and ref.similarity >= fallback_min
            if yolo_hit or ref_hit:
                break

            ref_sim = ref.similarity if ref else 0.0
            self.get_logger().warn(
                f"复检未确认 bottle attempt={attempt + 1} "
                f"yolo={det.bottle_score:.3f} ref={ref_sim:.3f}<{fallback_min:.2f} "
                f"({cap_ms:.0f}ms)，重采"
            )

        total_ms = (time.monotonic() - t0) * 1000.0
        if det is None and frame is None:
            self.get_logger().error(f"复检采帧全部失败（{total_ms:.0f}ms）→ 尝试绕障")
            self._start_detour()
            return

        if det is None:
            from trash_bottle_yolo import BottleDetection

            det = BottleDetection(
                bottle_score=0.0,
                bbox=None,
                all_detections=[],
                raw_log="recheck_empty",
            )

        fallback_min, close_tag = self._bottle_ref_fallback_threshold(
            det, self._last_blur_score
        )
        yolo_ok = bottle_triggers(
            det,
            self.cfg,
            recheck=True,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=self._bottle_score_margin,
        )
        ref_ok = ref is not None and ref.similarity >= fallback_min

        score_msg = Float32()
        score_msg.data = float(det.bottle_score)
        self.bottle_score_pub.publish(score_msg)
        self.get_logger().info(f"复检耗时 cap={cap_ms:.0f}ms total={total_ms:.0f}ms")

        if yolo_ok:
            why = bottle_trigger_reason(
                det,
                self.cfg,
                recheck=True,
                frame_width=self.args.width,
                frame_height=self.args.height,
                score_margin=self._bottle_score_margin,
            )
            self.get_logger().warn(
                f"复检: bottle 仍在 YOLO score={det.bottle_score:.3f} "
                f"({why}) → 启动绕障"
            )
            result = Int8()
            result.data = 1
            self.recheck_result_pub.publish(result)
            self._start_detour()
            return

        if ref_ok:
            tag = f"参考图({close_tag})" if close_tag else "参考图"
            self.get_logger().warn(
                f"复检: bottle 仍在 {tag} sim={ref.similarity:.3f} "
                f"({ref.best_name}) → 启动绕障"
            )
            result = Int8()
            result.data = 1
            self.recheck_result_pub.publish(result)
            self._start_detour()
            return

        ref_sim = ref.similarity if ref else 0.0
        result = Int8()
        result.data = 0
        self.recheck_result_pub.publish(result)
        cleared = Bool()
        cleared.data = True
        self.bottle_cleared_pub.publish(cleared)
        self.get_logger().info(
            f"复检: bottle 已消失 yolo={det.bottle_score:.3f} "
            f"ref={ref_sim:.3f}<{fallback_min:.2f} → 恢复前进"
        )
        self._resume_forward()

    def _resume_forward(self) -> None:
        if self._active_behavior == "bottle" and self.phase != Phase.DETOUR:
            self._active_behavior = None
        super()._resume_forward()

    def _on_detour_state(self, msg: String) -> None:
        if self.phase != Phase.DETOUR:
            return
        if "DONE" in msg.data.upper():
            reason = self._detour_reason
            self.get_logger().info(f"绕障完成({reason})，恢复巡航")
            if reason == "obstacle":
                if (
                    self._detour_node is not None
                    and hasattr(self._detour_node, "tracker")
                    and self._detour_node.tracker.theta0 is not None
                ):
                    self._obstacle_cruise_theta0 = self._detour_node.tracker.theta0
                yaw_e = self._obstacle_yaw_error_deg()
                cum = 0.0
                if self._detour_node is not None and hasattr(
                    self._detour_node, "tracker"
                ):
                    cum = self._detour_node.tracker.cumulative_deviation_deg()
                self.get_logger().info(
                    f"绕障航向统计 θ0偏差={yaw_e:+.1f}° 累计转弯误差={cum:+.1f}°"
                )
                self._arm_obstacle_resume_yaw_trim()
            if reason == "obstacle" and self._obstacle_suppress_after_sec > 0:
                self._obstacle_cooldown_until = (
                    time.monotonic() + self._obstacle_suppress_after_sec
                )
                self.get_logger().info(
                    f"纸盒视觉冷却 {self._obstacle_suppress_after_sec:.0f}s，避免刚绕完又误触"
                )
            if reason == "bottle" and self._bottle_suppress_after_sec > 0:
                self._bottle_cooldown_until = (
                    time.monotonic() + self._bottle_suppress_after_sec
                )
                self.get_logger().info(
                    f"bottle 视觉冷却 {self._bottle_suppress_after_sec:.0f}s，避免刚绕完又误触"
                )
            self._active_behavior = None
            self._detour_reason = "bottle"
            if self._detour_node is not None and hasattr(self._detour_node, "pause"):
                self._detour_node.pause()
            self.phase = Phase.CRUISE_FWD
            self._publish_state()
            if reason == "bottle":
                done = Bool()
                done.data = True
                self._detour_done_pub.publish(done)

    def _disarm_visual(self) -> None:
        self._armed_kind = None
        self._armed_miss = 0

    def _bottle_visual_ready(self, det) -> bool:
        if not bottle_triggers(
            det,
            self.cfg,
            recheck=False,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=self._bottle_score_margin,
        ):
            return False
        h_ratio = det.bbox_h_ratio(self.args.height)
        return self._should_trigger_spin(det.bottle_score, h_ratio)

    def _obstacle_visual_ready(self, frame_det) -> bool:
        hit = frame_det.obstacle
        if hit is None or self._obstacle_on_cooldown():
            return False
        return obstacle_triggers(
            hit,
            self.obstacle_cfg,
            confirm_streak=self._obstacle_confirm_streak,
            score_margin=self._obstacle_score_margin,
            frame_width=self.args.width,
            frame_height=self.args.height,
        )

    def _update_visual_latch(self, frame_det) -> None:
        if not self._visual_latch_enabled or self._armed_kind is not None:
            return
        for item in self._priority:
            if item == "bottle" and self._bottle_enabled and self._bottle_visual_ready(
                frame_det.bottle
            ):
                self._armed_kind = "bottle"
                self._armed_miss = 0
                self.get_logger().warn(
                    "bottle 视觉确认（正前方），继续前进等待雷达 ≤"
                    f"{self._radar_cfg.trigger_max_m*100:.0f}cm"
                )
                return
            if item == "obstacle" and self._obstacle_enabled and self._obstacle_visual_ready(
                frame_det
            ):
                self._armed_kind = "obstacle"
                self._armed_miss = 0
                hit = frame_det.obstacle
                self.get_logger().warn(
                    f"纸盒视觉确认 {hit.coco_class if hit else ''}（正前方），"
                    f"继续前进等待雷达 ≤{self._radar_cfg.trigger_max_m*100:.0f}cm"
                )
                return

    def _maintain_visual_latch(self, frame_det) -> bool:
        """锁存期间视觉仍可见则保持，否则累计 miss；返回 False 表示已失效。"""
        if self._armed_kind == "bottle":
            if self._bottle_visual_ready(frame_det.bottle):
                self._armed_miss = 0
                return True
        elif self._armed_kind == "obstacle":
            if self._obstacle_visual_ready(frame_det):
                self._armed_miss = 0
                return True
        self._armed_miss += 1
        if self._armed_miss > self._visual_latch_miss_max:
            self.get_logger().info(
                f"视觉锁存失效({self._armed_kind})，连续 {self._armed_miss} 帧未达标"
            )
            self._disarm_visual()
            return False
        return True

    def _try_armed_radar_trigger(self, frame_det, lx: float) -> bool:
        if self._armed_kind is None:
            return False
        if not self._maintain_visual_latch(frame_det):
            return False
        radar_ok, radar_why = self._radar_gate_ok()
        if not radar_ok:
            return False
        if self._armed_kind == "bottle":
            self._disarm_visual()
            return self._execute_bottle_trigger(frame_det.bottle, radar_why)
        if self._armed_kind == "obstacle":
            self._disarm_visual()
            return self._execute_obstacle_trigger(frame_det, radar_why)
        return False

    def _execute_bottle_trigger(
        self,
        det,
        radar_why: str,
        *,
        ref: RefMatchResult | None = None,
    ) -> bool:
        if self._bottle_on_cooldown():
            self.get_logger().info("bottle 冷却中，忽略触发")
            return False
        fallback_min, close_tag = self._bottle_ref_fallback_threshold(
            det, self._last_blur_score
        )
        yolo_ok = bottle_triggers(
            det,
            self.cfg,
            recheck=False,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=self._bottle_score_margin,
        )
        if yolo_ok:
            score = det.bottle_score
            h_ratio = det.bbox_h_ratio(self.args.height)
            why = bottle_trigger_reason(
                det,
                self.cfg,
                recheck=False,
                frame_width=self.args.width,
                frame_height=self.args.height,
                score_margin=self._bottle_score_margin,
            )
            self.get_logger().warn(
                f"bottle 确认 YOLO（{radar_why}）score={score:.3f} "
                f"h_ratio={h_ratio:.2f} ({why})"
            )
        elif ref and ref.similarity >= fallback_min:
            tag = f"参考图直触({close_tag})" if close_tag else "参考图直触"
            self.get_logger().warn(
                f"bottle 确认 {tag} sim={ref.similarity:.3f} "
                f"({ref.best_name}) （{radar_why}）"
            )
        else:
            return False
        det_msg = Bool()
        det_msg.data = True
        self.bottle_detected_pub.publish(det_msg)
        self._active_behavior = "bottle"
        self.confirm_streak = 0
        self._obstacle_confirm_streak = 0
        self._stop()
        self.spin_loops = 0
        self._start_spin()
        return True

    def _execute_obstacle_trigger(
        self,
        frame_det,
        radar_why: str,
        *,
        ref: RefMatchResult | None = None,
    ) -> bool:
        hit = frame_det.obstacle
        fallback_min, close_tag = self._obstacle_ref_fallback_threshold(
            frame_det, self._last_blur_score
        )
        yolo_ok = hit is not None and obstacle_triggers(
            hit,
            self.obstacle_cfg,
            confirm_streak=self._obstacle_confirm_streak,
            score_margin=self._obstacle_score_margin,
            frame_width=self.args.width,
            frame_height=self.args.height,
        )

        if yolo_ok:
            self.get_logger().warn(
                f"*** 纸盒确认 YOLO {hit.coco_class} score={hit.score:.3f} "
                f"streak={self._obstacle_confirm_streak} （{radar_why}）→ 启动绕障 ***"
            )
        elif ref and ref.similarity >= fallback_min:
            tag = f"参考图兜底({close_tag})" if close_tag else "参考图兜底"
            self.get_logger().warn(
                f"*** 纸盒确认 {tag} sim={ref.similarity:.3f} "
                f"({ref.best_name}) （{radar_why}）→ 启动绕障 ***"
            )
        else:
            return False
        det_msg = Bool()
        det_msg.data = True
        self.obstacle_detected_pub.publish(det_msg)
        self.confirm_streak = 0
        self._obstacle_confirm_streak = 0
        self._start_obstacle_detour()
        return True

    def _peek_obstacle_candidate(self, frame_det, lx: float) -> _CruiseCandidate | None:
        if not self._obstacle_enabled or self._obstacle_on_cooldown():
            return None
        if self._obstacle_trigger_blocked():
            return None
        if self._visual_latch_enabled and self._armed_kind is not None:
            return None

        hit = frame_det.obstacle

        # ① YOLO 主路径（优先级高于参考图）
        if hit is not None and obstacle_triggers(
            hit,
            self.obstacle_cfg,
            confirm_streak=self._obstacle_confirm_streak,
            score_margin=self._obstacle_score_margin,
            frame_width=self.args.width,
            frame_height=self.args.height,
        ):
            self._ref_confirm_streak = 0
            return _CruiseCandidate(
                "obstacle",
                float(hit.score),
                f"YOLO {hit.coco_class} score={hit.score:.3f}",
            )

        # ② 参考图兜底：yolo_primary 时须 YOLO 见映射类，或 sim 极高
        ref = self._last_ref
        fallback_min, close_tag = self._obstacle_ref_fallback_threshold(
            frame_det, self._last_blur_score
        )
        if ref and ref.similarity >= fallback_min:
            ref_ok, ref_why = obstacle_ref_may_trigger(
                frame_det,
                self.obstacle_cfg,
                ref.similarity,
                fallback_min=fallback_min,
            )
            if ref_ok:
                need = int(
                    (self.obstacle_cfg.get("ref_match") or {}).get(
                        "confirm_frames",
                        self.obstacle_cfg.get("confirm", {}).get("frames", 1),
                    )
                )
                self._ref_confirm_streak += 1
                if self._ref_confirm_streak >= need:
                    z = getattr(ref, "best_zoom", 1.0)
                    tag = f"参考图兜底({close_tag})" if close_tag else "参考图兜底"
                    return _CruiseCandidate(
                        "obstacle",
                        float(ref.similarity),
                        f"{tag} sim={ref.similarity:.3f} ({ref.best_name} z{z:.1f}x) {ref_why}",
                    )
            elif self._ref_confirm_streak == 0 and ref.similarity >= fallback_min:
                self.get_logger().info(
                    f"[ref] 纸盒参考 sim={ref.similarity:.3f} 未触发: {ref_why}",
                    throttle_duration_sec=3.0,
                )
        else:
            self._ref_confirm_streak = 0

        return None

    def _peek_bottle_candidate(self, frame_det, lx: float) -> _CruiseCandidate | None:
        if not self._bottle_enabled:
            return None
        if self._bottle_on_cooldown():
            return None
        if self._visual_latch_enabled and self._armed_kind is not None:
            return None

        det = frame_det.bottle
        # ① YOLO 主路径（优先级高于参考图）
        if bottle_triggers(
            det,
            self.cfg,
            recheck=False,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=self._bottle_score_margin,
        ):
            if not self._should_trigger_spin(det.bottle_score, det.bbox_h_ratio(self.args.height)):
                return None
            self._bottle_ref_confirm_streak = 0
            cls = getattr(det, "matched_class", "bottle")
            why = bottle_trigger_reason(
                det,
                self.cfg,
                recheck=False,
                frame_width=self.args.width,
                frame_height=self.args.height,
                score_margin=self._bottle_score_margin,
            )
            return _CruiseCandidate("bottle", float(det.bottle_score), f"YOLO {cls} {why}")

        # ② 参考图：sim≥min_similarity 可直接触发（YOLO 未达标时）
        ref = self._last_bottle_ref
        fallback_min, close_tag = self._bottle_ref_fallback_threshold(
            det, self._last_blur_score
        )
        if ref and ref.similarity >= fallback_min:
            need = int(self.cfg.get("confirm", {}).get("frames", 1))
            self._bottle_ref_confirm_streak += 1
            if self._bottle_ref_confirm_streak >= need:
                z = getattr(ref, "best_zoom", 1.0)
                tag = f"参考图直触({close_tag})" if close_tag else "参考图直触"
                return _CruiseCandidate(
                    "bottle",
                    float(ref.similarity),
                    f"{tag} sim={ref.similarity:.3f} ({ref.best_name} z{z:.1f}x)",
                )
        else:
            self._bottle_ref_confirm_streak = 0

        return None

    def _dispatch_cruise_candidate(
        self, cand: _CruiseCandidate, frame_det, lx: float
    ) -> bool:
        radar_ok, radar_why = self._radar_gate_ok()
        if not radar_ok:
            self.get_logger().info(
                f"[cruise] {cand.kind} 达标({cand.label}) 但雷达未达标: {radar_why}"
            )
            return False
        self.get_logger().warn(
            f"[cruise] 触发 {cand.kind} strength={cand.strength:.3f} ({cand.label})"
        )
        if cand.kind == "obstacle":
            self._ref_confirm_streak = 0
            ref_arg = (
                self._last_ref
                if cand.label.startswith("参考图") and self._last_ref
                else None
            )
            return self._execute_obstacle_trigger(
                frame_det, radar_why, ref=ref_arg
            )
        self._bottle_ref_confirm_streak = 0
        ref_arg = (
            self._last_bottle_ref
            if cand.label.startswith("参考图") and self._last_bottle_ref
            else None
        )
        return self._execute_bottle_trigger(frame_det.bottle, radar_why, ref=ref_arg)

    def _resolve_parallel_cruise(self, frame_det, lx: float) -> bool:
        """纸盒 YOLO 优先、参考图 sim≥0.85 兜底；与 bottle 同帧达标时比置信度。"""
        obs = self._peek_obstacle_candidate(frame_det, lx)
        bot = self._peek_bottle_candidate(frame_det, lx)
        if obs is None and bot is None:
            return False
        if obs is not None and bot is not None:
            if obs.strength >= bot.strength:
                self.get_logger().info(
                    f"[cruise] 同帧 bottle={bot.strength:.3f} vs 纸盒={obs.strength:.3f} "
                    f"→ 纸盒 ({obs.label})"
                )
                return self._dispatch_cruise_candidate(obs, frame_det, lx)
            self.get_logger().info(
                f"[cruise] 同帧 bottle={bot.strength:.3f} vs 纸盒={obs.strength:.3f} "
                f"→ bottle ({bot.label})"
            )
            return self._dispatch_cruise_candidate(bot, frame_det, lx)
        if obs is not None:
            return self._dispatch_cruise_candidate(obs, frame_det, lx)
        return self._dispatch_cruise_candidate(bot, frame_det, lx)

    def _detect_cruise_frame(self, frame):
        frame_det = detect_frame(
            frame,
            bottle_cfg=self.cfg,
            obstacle_cfg=self.obstacle_cfg,
            score_margin=self._obstacle_score_margin,
            bottle_score_margin=self._bottle_score_margin,
            infer_timeout_sec=self._yolo_infer_timeout,
        )
        if (
            not frame_det.bottle.all_detections
            and frame_det.backend == "none"
        ):
            self.get_logger().warn(
                "YOLO daemon 不可用，请检查 BPU 进程",
                throttle_duration_sec=5.0,
            )
        self._note_yolo_inference(frame_det.bottle)
        return frame_det

    def _vision_step(self) -> None:
        if self.phase == Phase.WARMUP:
            super()._vision_step()
            return

        if self.phase != Phase.CRUISE_FWD:
            return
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

        t_loop = time.monotonic()
        frame_det = self._detect_cruise_frame(frame)
        yolo_ms = float(getattr(frame_det, "latency_ms", 0.0))

        if self._ref_matcher.enabled:
            self._ref_matcher.submit(frame)
            self._last_ref = self._ref_matcher.last
        else:
            self._last_ref = None
        if self._bottle_ref_matcher.enabled:
            self._bottle_ref_matcher.submit(frame)
            self._last_bottle_ref = self._bottle_ref_matcher.last
        else:
            self._last_bottle_ref = None

        bs = blur_score(frame)
        self._last_blur_score = bs
        if bs < self._blur_warn_score and not self._blur_warned:
            self._blur_warned = True
            self.get_logger().warn(
                f"画面严重失焦 S_blur={bs:.1f}<{self._blur_warn_score:.0f}，"
                "YOLO/参考图均可能失效 — 请稍后退至纸盒占画面约60%且清晰"
            )
        elif bs >= self._blur_warn_score:
            self._blur_warned = False

        lx = float(self.cfg["resume"]["cruise_linear_x"])
        cap_ms = float(getattr(self.cap, "last_capture_ms", 0.0))
        loop_ms = (time.monotonic() - t_loop) * 1000.0
        if self._cruise_trace_idx % max(1, self._trace_cruise_interval * 5) == 0:
            self.get_logger().info(
                f"[perf] cap={cap_ms:.0f}ms yolo={yolo_ms:.0f}ms loop={loop_ms:.0f}ms "
                f"cam~{getattr(self.cap, 'estimated_hz', 0):.1f}Hz",
                throttle_duration_sec=4.0,
            )
        action_tag = "cruise"

        # 更新 streak（供视觉锁存与 trace 使用）
        self._obstacle_confirm_streak = update_obstacle_streak(
            frame_det.obstacle,
            self.obstacle_cfg,
            self._obstacle_confirm_streak,
            self._obstacle_score_margin,
        )
        if bottle_triggers(
            frame_det.bottle,
            self.cfg,
            recheck=False,
            frame_width=self.args.width,
            frame_height=self.args.height,
            score_margin=self._bottle_score_margin,
        ):
            self._update_confirm_streak(frame_det.bottle)
        else:
            self._update_confirm_streak(frame_det.bottle)

        if self._trace_cruise:
            hit = frame_det.obstacle
            near_trig = (
                (hit is not None and hit.score >= 0.15)
                or frame_det.bottle.bottle_score >= 0.15
                or (self._last_ref and self._last_ref.similarity >= 0.45)
                or (self._last_bottle_ref and self._last_bottle_ref.similarity >= 0.45)
            )
            if near_trig or self._cruise_trace_idx % self._trace_cruise_interval == 0:
                preview_obs_streak = update_obstacle_streak(
                    hit,
                    self.obstacle_cfg,
                    self._obstacle_confirm_streak,
                    self._obstacle_score_margin,
                )
                preview_bottle_streak = self.confirm_streak
                if bottle_triggers(
                    frame_det.bottle,
                    self.cfg,
                    recheck=False,
                    frame_width=self.args.width,
                    frame_height=self.args.height,
                    score_margin=self._bottle_score_margin,
                ):
                    preview_bottle_streak = self.confirm_streak
                radar_ok, radar_why = self._radar_gate_ok()
                ref = self._last_ref
                ref_txt = ""
                if ref and ref.similarity > 0:
                    z = getattr(ref, "best_zoom", 1.0)
                    fb_min, _ = self._obstacle_ref_fallback_threshold(
                        frame_det, self._last_blur_score
                    )
                    fb = "→纸盒兜底" if ref.similarity >= fb_min else ""
                    ref_txt = (
                        f"  ref_sim={ref.similarity:.3f}({ref.best_name} z{z:.1f}x){fb}"
                    )
                bot_ref = self._last_bottle_ref
                if bot_ref and bot_ref.similarity > 0:
                    z = getattr(bot_ref, "best_zoom", 1.0)
                    fb_min, _ = self._bottle_ref_fallback_threshold(
                        frame_det.bottle, self._last_blur_score
                    )
                    fb = "→bottle直触" if bot_ref.similarity >= fb_min else ""
                    ref_txt += (
                        f"  bottle_ref={bot_ref.similarity:.3f}({bot_ref.best_name} z{z:.1f}x){fb}"
                    )
                trace = format_cruise_trace(
                    frame_det,
                    frame_idx=self._cruise_trace_idx,
                    bottle_cfg=self.cfg,
                    obstacle_cfg=self.obstacle_cfg,
                    score_margin=self._obstacle_score_margin,
                    bottle_score_margin=self._bottle_score_margin,
                    frame_width=self.args.width,
                    frame_height=self.args.height,
                    cap_ms=cap_ms,
                    obstacle_streak=preview_obs_streak,
                    bottle_streak=preview_bottle_streak,
                    cruise_vx=lx,
                    radar_d_front=self._d_front,
                    scan_live=self._last_scan_mono > 0.0,
                    scan_stale=scan_is_stale(self._last_scan_mono, self._radar_cfg),
                    radar_gate_enabled=self._radar_cfg.enabled,
                    radar_gate_ok=radar_ok if self._radar_cfg.enabled else None,
                    radar_gate_reason=radar_why,
                )
                for line in trace.splitlines():
                    self.get_logger().info(line)
                if ref_txt:
                    self.get_logger().info(f"  [参考图]{ref_txt.strip()}")
        self._cruise_trace_idx += 1

        # 发布分数供 monitor
        hit = frame_det.obstacle
        obs_msg = Float32()
        obs_msg.data = float(hit.score if hit else (self._last_ref.similarity if self._last_ref else 0.0))
        self.obstacle_score_pub.publish(obs_msg)
        bot_msg = Float32()
        bot_msg.data = float(frame_det.bottle.bottle_score)
        self.bottle_score_pub.publish(bot_msg)

        if self._visual_latch_enabled:
            self._update_visual_latch(frame_det)
            if self._try_armed_radar_trigger(frame_det, lx):
                tag = "bottle_trigger" if self._active_behavior == "bottle" else "obstacle_trigger"
                self._save_yolo_test_frame(frame, frame_det, tag=tag)
                return

        if self._resolve_parallel_cruise(frame_det, lx):
            tag = "obstacle_trigger" if self._active_behavior == "obstacle" else "bottle_trigger"
            self._save_yolo_test_frame(frame, frame_det, tag=tag)
            return

        if self._armed_kind:
            action_tag = f"armed_{self._armed_kind}"
        self._save_yolo_test_frame(frame, frame_det, tag=action_tag)

        lx, wz = self._cruise_cmd_with_yaw_trim(lx)
        self._publish_cmd(lx, wz)
        if not self._trace_cruise:
            det = frame_det.bottle
            bwhy = bottle_trigger_reason(
                det,
                self.cfg,
                recheck=False,
                frame_width=self.args.width,
                frame_height=self.args.height,
                score_margin=self._bottle_score_margin,
            )
            owhy = obstacle_trigger_reason(
                frame_det.obstacle, self.obstacle_cfg, self._obstacle_score_margin
            )
            top = format_top_detections(det.all_detections)
            self.get_logger().info(
                f"[cruise] bottle={det.bottle_score:.3f}({bwhy})  "
                f"纸盒={frame_det.obstacle.score if frame_det.obstacle else 0:.3f}({owhy})  "
                f"yolo={frame_det.latency_ms:.0f}ms cap={cap_ms:.0f}ms  top=[{top}] → 前进"
            )


def build_parser() -> argparse.ArgumentParser:
    p = bottle_parser()
    p.description = "统一视觉：bottle + 纸盒 → 各自行为"
    p.add_argument(
        "--master-config",
        type=Path,
        default=CAMERA_ROOT / "config" / "vision_behaviors.yaml",
    )
    p.add_argument("--bottle-config", type=Path, default=None, help="覆盖 master 内 bottle 配置路径")
    p.add_argument("--obstacle-config", type=Path, default=None, help="覆盖 master 内 obstacle 配置路径")
    p.add_argument("--bottle-only", action="store_true", help="仅 bottle（等同旧 trash 节点）")
    p.add_argument("--obstacle-only", action="store_true", help="仅纸盒绕障")
    p.add_argument(
        "--quiet-cruise",
        action="store_true",
        help="关闭巡航每帧完整 TRACE 日志（默认开启详细追踪）",
    )
    p.add_argument(
        "--save-yolo-frames",
        action="store_true",
        help="实车巡航时保存 TROS 原厂框图（慢，会暂停 BPU，默认关闭）",
    )
    p.add_argument(
        "--no-yolo-frames",
        action="store_true",
        help="（已默认关闭）不保存 yolo_test_frames",
    )
    p.add_argument(
        "--keep-yolo-frames",
        action="store_true",
        help="启动时不清空 output/yolo_test_frames（默认每次 run 清空）",
    )
    p.add_argument(
        "--tros-frame-queue",
        type=int,
        default=4,
        help="YOLO原厂框图 TROS 后台渲染最大排队数（默认4）",
    )
    return p


def apply_master_motion_overrides(bottle_cfg: dict, master: dict) -> None:
    cruise = master.get("cruise") or {}
    if cruise.get("linear_x") is not None:
        bottle_cfg.setdefault("resume", {})["cruise_linear_x"] = float(cruise["linear_x"])
    if master.get("vision_hz") is not None:
        bottle_cfg.setdefault("confirm", {})["vision_hz"] = float(master["vision_hz"])
    yolo = master.get("yolo") or {}
    if yolo.get("infer_timeout_sec") is not None:
        bottle_cfg.setdefault("yolo", {})["infer_timeout_sec"] = float(
            yolo["infer_timeout_sec"]
        )


def wait_for_imu_stream(timeout_sec: float = 8.0) -> bool:
    """启动前确认 /imu 真有数据（不只 topic 存在）。"""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Imu

    class ImuWaiter(Node):
        def __init__(self) -> None:
            super().__init__("imu_waiter")
            self.count = 0
            self.create_subscription(Imu, "/imu", self._cb, 10)

        def _cb(self, _msg: Imu) -> None:
            self.count += 1

    waiter = ImuWaiter()
    executor = SingleThreadedExecutor()
    executor.add_node(waiter)
    deadline = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if waiter.count > 0:
                return True
        return False
    finally:
        executor.remove_node(waiter)
        waiter.destroy_node()


def wait_for_scan_stream(timeout_sec: float = 8.0) -> bool:
    """启动前确认 /scan 真有数据（不只 topic 存在）。"""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    class ScanWaiter(Node):
        def __init__(self) -> None:
            super().__init__("scan_waiter")
            self.count = 0
            self.create_subscription(
                LaserScan, "/scan", self._cb, qos_profile_sensor_data
            )

        def _cb(self, _msg: LaserScan) -> None:
            self.count += 1

    waiter = ScanWaiter()
    executor = SingleThreadedExecutor()
    executor.add_node(waiter)
    deadline = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if waiter.count > 0:
                return True
        return False
    finally:
        executor.remove_node(waiter)
        waiter.destroy_node()


def main() -> int:
    args = build_parser().parse_args()
    master = load_vision_behaviors_config(args.master_config)

    beh = master.get("behaviors", {})
    bottle_path = args.bottle_config or CAMERA_ROOT / beh.get("bottle", {}).get(
        "config", "config/yolo_trash_bottle.yaml"
    )
    obstacle_path = args.obstacle_config or CAMERA_ROOT / beh.get("obstacle", {}).get(
        "config", "config/yolo_obstacle.yaml"
    )
    bottle_cfg = load_trash_bottle_config(bottle_path)
    obstacle_cfg = load_obstacle_config(obstacle_path)
    apply_master_motion_overrides(bottle_cfg, master)

    cap_cfg = master.get("capture") or {}
    args.capture_backend = str(cap_cfg.get("backend", "auto"))
    args.capture_pipeline = bool(cap_cfg.get("pipeline", True))

    if args.bottle_only:
        master.setdefault("behaviors", {})["obstacle"] = {"enabled": False}
    if args.obstacle_only:
        master.setdefault("behaviors", {})["bottle"] = {"enabled": False}
        master["priority"] = ["obstacle"]

    if args.save_yolo_frames and not args.keep_yolo_frames:
        from yolo_test_frame_sink import clear_yolo_test_frames

        cleared = clear_yolo_test_frames()
        print(f"[OK] 已清空 YOLO 测试框图目录: {cleared}")

    rclpy.init()
    if not args.dry_run and not args.mock_yolo:
        if not wait_for_imu_stream(8.0):
            print(
                "ERROR: /imu 8s 内无数据。"
                "请确认 T1 run_chassis.sh 在运行且不要用 Ctrl+C 关闭；"
                "T1 重启后须重启 T3",
                file=sys.stderr,
            )
            rclpy.shutdown()
            return 1
        print("[OK] /imu 数据流正常")
        if not wait_for_scan_stream(8.0):
            print(
                "ERROR: /scan 8s 内无数据。"
                "请确认 T2 run_ydlidar_sdk.sh 在运行；"
                "topic 存在但收不到多为 QoS 不匹配，重启 T2 后再启 T3",
                file=sys.stderr,
            )
            rclpy.shutdown()
            return 1
        print("[OK] /scan 数据流正常")
    node = VisionBehaviorNode(args, bottle_cfg, master, obstacle_cfg)
    if not args.mock_yolo:
        node.prepare_yolo_daemon()
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor()
    node.set_executor(executor)
    executor.add_node(node)
    node.preload_detour_nodes()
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
        if getattr(node, "_tros_archive", None) is not None:
            node.get_logger().info("等待 YOLO 原厂框图 TROS 渲染队列结束…")
            node._tros_archive.stop(drain_timeout_sec=120.0)
        node._teardown_detour(destroy=True)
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
