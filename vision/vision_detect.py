"""统一视觉检测 — 单帧 YOLO 解析 bottle + 纸盒，并格式化巡航 TRACE 日志。

数据流：
  detect_frame() → YoloBpuDaemon.detect_bgr() → FrameDetection
    ├─ bottle:  BottleDetection（bottle/cup/wine glass 映射）
    └─ obstacle: ObstacleHit | None（refrigerator/suitcase/vase → 纸盒）

触发逻辑分散在 bottle_triggers / obstacle_triggers / obstacle_ref_may_trigger。
format_cruise_trace() 供终端打印 [TRACE] 块（score、bbox、动作建议）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from obstacle_yolo import (
    ObstacleHit,
    bbox_features,
    filter_obstacle_hits,
    load_obstacle_config,
    mapped_class_names,
    obstacle_passes_position,
    obstacle_position_reason,
    pick_best_obstacle_hit,
)
from trash_bottle_yolo import (
    BottleDetection,
    bottle_detection_from_dets,
    bottle_trigger_reason,
    bottle_triggers,
    effective_bottle_thresh,
    get_daemon,
    load_trash_bottle_config,
    mapped_bottle_classes,
)

CAMERA_ROOT = Path(__file__).resolve().parent
DEFAULT_MASTER = CAMERA_ROOT / "config" / "vision_behaviors.yaml"


@dataclass
class FrameDetection:
    bottle: BottleDetection
    obstacle: ObstacleHit | None
    latency_ms: float = 0.0
    backend: str = "daemon"


def load_vision_behaviors_config(path: Path | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_MASTER
    with open(cfg_path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _from_daemon_result(
    res: Any,
    obstacle_cfg: dict[str, Any],
    bottle_cfg: dict[str, Any],
    obstacle_margin: float = 0.0,
) -> FrameDetection:
    dets = list(res.all_detections or [])
    if not dets and res.all_types:
        dets = [(cls, sc, (0, 0, 0, 0)) for cls, sc in res.all_types]
    names = [d[0] for d in dets]
    scores = [d[1] for d in dets]
    bboxes = [d[2] for d in dets]
    hits = filter_obstacle_hits(
        names, scores, bboxes, obstacle_cfg, score_margin=obstacle_margin
    )
    best_obstacle = pick_best_obstacle_hit(hits, obstacle_cfg)
    bottle = bottle_detection_from_dets(
        dets,
        bottle_cfg,
        raw_log="daemon",
        latency_ms=res.latency_ms,
        backend="daemon",
        inference_ok=bool(getattr(res, "inference_ok", True)),
        timed_out=bool(getattr(res, "timed_out", False)),
    )
    return FrameDetection(bottle, best_obstacle, res.latency_ms, "daemon")


def detect_frame(
    frame: np.ndarray,
    *,
    bottle_cfg: dict[str, Any] | None = None,
    obstacle_cfg: dict[str, Any] | None = None,
    score_margin: float = 0.0,
    bottle_score_margin: float | None = None,
    infer_timeout_sec: float = 0.35,
) -> FrameDetection:
    bottle_cfg = bottle_cfg or load_trash_bottle_config()
    obstacle_cfg = obstacle_cfg or load_obstacle_config()
    b_margin = score_margin if bottle_score_margin is None else bottle_score_margin
    daemon = get_daemon()
    if daemon is not None and daemon.alive:
        return _from_daemon_result(
            daemon.detect_bgr(frame, timeout_sec=infer_timeout_sec),
            obstacle_cfg,
            bottle_cfg,
            obstacle_margin=score_margin,
        )

    # 巡航阶段禁止 TROS 冷启动（~8s），仅返回空结果
    empty = BottleDetection(
        bottle_score=0.0,
        bbox=None,
        all_detections=[],
        raw_log="no-daemon",
        latency_ms=0.0,
        backend="none",
    )
    return FrameDetection(empty, None, 0.0, "none")


def effective_obstacle_thresh(
    coco_class: str, cfg: dict[str, Any], score_margin: float = 0.0
) -> float:
    rules = cfg.get("obstacle_classes") or {}
    rule = rules.get(coco_class, {})
    base = float(rule.get("min_confidence", 0.25))
    return max(0.05, base - float(score_margin))


def raw_mapped_obstacle_in_frame(
    frame_det: FrameDetection,
    obstacle_cfg: dict[str, Any],
    *,
    min_score: float = 0.12,
) -> tuple[bool, str]:
    """YOLO 原始输出是否含纸盒映射类（与矩形区/触发阈过滤无关）。"""
    dets = list(frame_det.bottle.all_detections or [])
    rules = obstacle_cfg.get("obstacle_classes") or {}
    best_cls = ""
    best_score = 0.0
    for cls, score, _ in dets:
        if cls not in rules:
            continue
        if score >= min_score and score > best_score:
            best_cls = cls
            best_score = score
    if best_cls:
        return True, f"{best_cls} s={best_score:.3f}"
    return False, ""


def obstacle_ref_may_trigger(
    frame_det: FrameDetection,
    obstacle_cfg: dict[str, Any],
    ref_sim: float,
    *,
    fallback_min: float,
) -> tuple[bool, str]:
    """参考图兜底是否允许触发（尊重 yolo_primary）。"""
    ref_cfg = obstacle_cfg.get("ref_match") or {}
    if ref_sim < fallback_min:
        return False, f"sim={ref_sim:.3f}<{fallback_min:.2f}"
    if not bool(ref_cfg.get("yolo_primary", False)):
        return True, "ref达标"
    present, why = raw_mapped_obstacle_in_frame(frame_det, obstacle_cfg)
    if present:
        return True, f"YOLO见映射类({why})+ref"
    strong_only = float(ref_cfg.get("min_similarity_without_yolo", 0.72))
    if ref_sim >= strong_only:
        return True, f"高sim={ref_sim:.3f}≥{strong_only:.2f}"
    return False, (
        f"YOLO无映射类(chair等不算) sim={ref_sim:.3f}<{strong_only:.2f} "
        f"(yolo_primary)"
    )


def obstacle_triggers(
    hit: ObstacleHit | None,
    cfg: dict[str, Any],
    *,
    confirm_streak: int = 1,
    score_margin: float = 0.0,
    frame_width: int = 640,
    frame_height: int = 480,
) -> bool:
    if hit is None:
        return False
    thresh = effective_obstacle_thresh(hit.coco_class, cfg, score_margin)
    if hit.score < thresh:
        return False
    if not obstacle_passes_position(
        hit, cfg, frame_width=frame_width, frame_height=frame_height
    ):
        return False
    confirm = cfg.get("confirm", {})
    need = int(confirm.get("frames", 1))
    strong = float(confirm.get("strong_hit_score", 0.45))
    if hit.score >= strong:
        return True
    return confirm_streak >= need


def obstacle_trigger_reason(
    hit: ObstacleHit | None,
    cfg: dict[str, Any],
    score_margin: float = 0.0,
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> str:
    if hit is None:
        return "无纸盒检测"
    thresh = effective_obstacle_thresh(hit.coco_class, cfg, score_margin)
    pos = obstacle_position_reason(
        hit, cfg, frame_width=frame_width, frame_height=frame_height
    )
    if hit.score < thresh:
        return f"{hit.coco_class} score={hit.score:.3f}<{thresh:.2f}"
    if not obstacle_passes_position(
        hit, cfg, frame_width=frame_width, frame_height=frame_height
    ):
        return f"纸盒({hit.coco_class}) score≥{thresh:.2f} 位置未达标({pos})"
    return f"{hit.display_name}({hit.coco_class}) score≥{thresh:.2f} {pos}"


def format_top_detections(
    detections: list[tuple[str, float, tuple[int, int, int, int]]] | None,
    *,
    n: int = 4,
) -> str:
    if not detections:
        return "YOLO空"
    top = sorted(detections, key=lambda d: d[1], reverse=True)[:n]
    return " ".join(f"{c}:{s:.2f}" for c, s, _ in top)


def _distance_stage(h_ratio: float) -> str:
    if h_ratio >= 0.45:
        return "近(标定区)"
    if h_ratio >= 0.32:
        return "中"
    if h_ratio >= 0.18:
        return "远"
    if h_ratio > 0.0:
        return "很远"
    return "无框"


def _raw_class_best(
    detections: list[tuple[str, float, tuple[int, int, int, int]]] | None,
    coco_class: str,
) -> tuple[str, float, tuple[int, int, int, int]] | None:
    if not detections:
        return None
    hits = [d for d in detections if d[0] == coco_class]
    if not hits:
        return None
    return max(hits, key=lambda d: d[1])


def format_cruise_trace(
    frame_det: FrameDetection,
    *,
    frame_idx: int,
    bottle_cfg: dict[str, Any],
    obstacle_cfg: dict[str, Any],
    score_margin: float = 0.0,
    bottle_score_margin: float = 0.0,
    frame_width: int = 640,
    frame_height: int = 480,
    cap_ms: float = 0.0,
    obstacle_streak: int = 0,
    bottle_streak: int = 0,
    cruise_vx: float = 0.0,
    radar_d_front: float = float("inf"),
    scan_live: bool = False,
    scan_stale: bool = True,
    radar_gate_enabled: bool = True,
    radar_gate_ok: bool | None = None,
    radar_gate_reason: str = "",
) -> str:
    lines: list[str] = []
    sep = "─" * 72
    lines.append(sep)
    lines.append(
        f"[TRACE #{frame_idx}]  cap={cap_ms:.0f}ms  yolo={frame_det.latency_ms:.0f}ms  "
        f"backend={frame_det.backend}  vx={cruise_vx:.2f}m/s  "
        f"周期≈{cap_ms + frame_det.latency_ms:.0f}ms"
    )

    if scan_live and not scan_stale:
        d_txt = f"{radar_d_front:.2f}m" if math.isfinite(radar_d_front) else "无回波"
        lines.append(f"  [激光] /scan=有  d_front={d_txt}")
    elif scan_live and scan_stale:
        lines.append("  [激光] /scan=超时(>0.5s无更新)")
    else:
        lines.append("  [激光] /scan=无  ←绕障需终端2启动雷达")

    if not radar_gate_enabled:
        lines.append("  [视觉门控] 关(纯视觉触发，不等待距离)")
    elif radar_gate_ok is None:
        lines.append("  [视觉门控] —")
    else:
        gate_txt = "OK" if radar_gate_ok else "未达标"
        lines.append(
            f"  [视觉门控] {gate_txt}  ({radar_gate_reason})"
        )

    dets = list(frame_det.bottle.all_detections or [])
    lines.append(f"  YOLO原始({len(dets)}): " + (
        " | ".join(
            f"{c} s={s:.3f} bb={list(bb)}"
            for c, s, bb in sorted(dets, key=lambda x: -x[1])[:8]
        ) if dets else "(空)"
    ))

    # bottle 映射类原始 + 判定
    b = frame_det.bottle
    b_thresh = effective_bottle_thresh(bottle_cfg, score_margin=bottle_score_margin)
    b_h = b.bbox_h_ratio(frame_height) if b.bbox else 0.0
    b_trig = bottle_triggers(
        b,
        bottle_cfg,
        recheck=False,
        frame_width=frame_width,
        frame_height=frame_height,
        score_margin=bottle_score_margin,
    )
    primary_b = str(bottle_cfg.get("primary_class") or bottle_cfg.get("target_class") or "bottle")
    for cls in mapped_bottle_classes(bottle_cfg):
        raw = _raw_class_best(dets, cls)
        tag = "主" if cls == primary_b else "备"
        if raw:
            _, rs, rbbox = raw
            feat = bbox_features(rbbox, frame_width=frame_width, frame_height=frame_height)
            lines.append(
                f"  [{cls}原始/{tag}] score={rs:.3f} 阈≥{b_thresh:.2f}  "
                f"h={feat['h_ratio']:.3f}  bbox={list(rbbox)}"
            )
        else:
            lines.append(f"  [{cls}原始/{tag}] (YOLO未输出)  阈≥{b_thresh:.2f}")
    lines.append(
        f"  [bottle判定] {getattr(b, 'matched_class', 'bottle')} score={b.bottle_score:.3f}  "
        f"阈≥{b_thresh:.2f}  h_ratio={b_h:.3f}({_distance_stage(b_h)})  "
        f"bbox={list(b.bbox) if b.bbox else None}  "
        f"触发={b_trig}  streak={bottle_streak}  "
        f"({bottle_trigger_reason(b, bottle_cfg, recheck=False, frame_width=frame_width, frame_height=frame_height, score_margin=bottle_score_margin)})"
    )

    # 映射类原始输出（主类 + 备用，即使被过滤也打印）
    o_strong = float(obstacle_cfg.get("confirm", {}).get("strong_hit_score", 0.45))
    pos_cfg = obstacle_cfg.get("position") or {}
    min_h = float(pos_cfg.get("min_h_ratio", 0.0))
    max_ox = float(pos_cfg.get("max_offset_x", 1.0))
    raw_any: list[tuple[str, float]] = []

    for cls in mapped_class_names(obstacle_cfg):
        raw = _raw_class_best(dets, cls)
        o_thresh = effective_obstacle_thresh(cls, obstacle_cfg, score_margin)
        tag = "主" if cls == str(obstacle_cfg.get("primary_class", "")) else "备"
        if raw:
            _, rs, rbbox = raw
            raw_any.append((cls, rs))
            feat = bbox_features(rbbox, frame_width=frame_width, frame_height=frame_height)
            score_ok = rs >= o_thresh
            pos_ok = feat["h_ratio"] >= min_h and abs(feat["offset_x"]) <= max_ox
            lines.append(
                f"  [{cls}原始/{tag}] score={rs:.3f} 阈≥{o_thresh:.2f} 强触≥{o_strong:.2f}  "
                f"h={feat['h_ratio']:.3f}({_distance_stage(feat['h_ratio'])})  "
                f"offset={feat['offset_x']:+.2f}  area={feat['area_ratio']:.3f}  "
                f"bbox={list(rbbox)}  score_ok={score_ok} pos_ok={pos_ok}"
            )
        else:
            lines.append(
                f"  [{cls}原始/{tag}] (YOLO未输出)  阈≥{o_thresh:.2f}  min_h≥{min_h:.2f}"
            )

    # filtered obstacle hit (what node uses)
    hit = frame_det.obstacle
    if hit:
        feat = bbox_features(hit.bbox, frame_width=frame_width, frame_height=frame_height)
        would = obstacle_triggers(
            hit,
            obstacle_cfg,
            confirm_streak=obstacle_streak,
            score_margin=score_margin,
            frame_width=frame_width,
            frame_height=frame_height,
        )
        lines.append(
            f"  [纸盒判定] {hit.coco_class} score={hit.score:.3f}  "
            f"h={feat['h_ratio']:.3f} offset={feat['offset_x']:+.2f}  "
            f"streak={obstacle_streak}  →绕障={would}  "
            f"({obstacle_trigger_reason(hit, obstacle_cfg, score_margin)})"
        )
    else:
        if raw_any:
            best_cls, best_rs = max(raw_any, key=lambda x: x[1])
            lines.append(
                f"  [纸盒判定] 过滤未过 最佳={best_cls} score={best_rs:.3f}  streak={obstacle_streak}  "
                f"(见上方映射类原始)"
            )
        else:
            lines.append(
                f"  [纸盒判定] 无命中  streak={obstacle_streak}  "
                f"({obstacle_trigger_reason(None, obstacle_cfg, score_margin)})"
            )

    action = "→ 前进"
    obs_vision = hit and obstacle_triggers(
        hit,
        obstacle_cfg,
        confirm_streak=obstacle_streak,
        score_margin=score_margin,
        frame_width=frame_width,
        frame_height=frame_height,
    )
    bottle_vision = b_trig and bottle_streak >= int(bottle_cfg.get("confirm", {}).get("frames", 1))
    if obs_vision:
        if radar_gate_ok is False:
            action = "→ 纸盒视觉达标，等雷达≤标定"
        elif radar_gate_ok is True:
            action = "→ 触发纸盒绕障(视觉)"
        else:
            action = "→ 触发纸盒绕障(纯视觉)"
    elif bottle_vision:
        if radar_gate_ok is False:
            action = "→ bottle视觉达标，等雷达≤标定"
        elif radar_gate_ok is True:
            action = "→ 触发bottle(视觉)"
        else:
            action = "→ 触发bottle(纯视觉)"
    lines.append(f"  [动作] {action}")
    lines.append(sep)
    return "\n".join(lines)


def update_obstacle_streak(
    hit: ObstacleHit | None,
    cfg: dict[str, Any],
    streak: int,
    score_margin: float = 0.0,
) -> int:
    if hit is None:
        return 0
    rules = cfg.get("obstacle_classes") or {}
    rule = rules.get(hit.coco_class)
    if rule is None:
        return 0
    thresh = effective_obstacle_thresh(hit.coco_class, cfg, score_margin)
    hold = float(cfg.get("confirm", {}).get("streak_hold_below", 0.18))
    if hit.score >= thresh:
        return streak + 1
    if hit.score < hold:
        return 0
    return streak
