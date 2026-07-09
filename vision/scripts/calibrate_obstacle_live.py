#!/usr/bin/env python3
"""纸盒障碍物 — 多帧 live 采样，按 BPU 不确定度重算阈值并写回 yolo_obstacle.yaml。"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from dataclasses import dataclass, field
from datetime import date
from pathlib import Path

import cv2
import rclpy
import yaml

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_util import V4L2MjpegCapture  # noqa: E402
from obstacle_yolo import (  # noqa: E402
    bbox_features,
    filter_obstacle_hits,
    load_obstacle_config,
    mapped_class_names,
    pick_best_obstacle_hit,
)
from trash_bottle_yolo import run_tros_yolo_on_image, set_daemon  # noqa: E402
from vision_detect import effective_obstacle_thresh, obstacle_triggers  # noqa: E402
from yolo_bpu_daemon import YoloBpuDaemon  # noqa: E402


@dataclass
class SampleRow:
    idx: int
    latency_ms: float
    cap_ms: float
    all_count: int
    backend: str = "bpu"
    hit_class: str | None = None
    hit_score: float = 0.0
    h_ratio: float = 0.0
    offset_x: float = 0.0
    area_ratio: float = 0.0
    bbox: list[int] | None = None
    would_trigger: bool = False


@dataclass
class ClassStats:
    scores: list[float] = field(default_factory=list)
    h_ratios: list[float] = field(default_factory=list)
    offsets: list[float] = field(default_factory=list)

    @property
    def n(self) -> int:
        return len(self.scores)

    def summary(self) -> dict:
        if not self.scores:
            return {"n": 0}
        return {
            "n": self.n,
            "score_min": min(self.scores),
            "score_max": max(self.scores),
            "score_mean": statistics.mean(self.scores),
            "score_stdev": statistics.pstdev(self.scores) if self.n > 1 else 0.0,
            "h_min": min(self.h_ratios),
            "h_mean": statistics.mean(self.h_ratios),
            "offset_mean": statistics.mean(self.offsets),
            "offset_abs_max": max(abs(x) for x in self.offsets),
        }


def recommend_threshold(
    scores: list[float],
    *,
    score_ratio: float,
    margin: float,
    floor: float = 0.18,
) -> float:
    if not scores:
        return floor
    base = min(scores)
    # 有效阈 = min_score * ratio - margin（vision_behaviors detection_score_margin）
    eff = max(floor, round(base * score_ratio - margin, 3))
    # yaml min_confidence 需满足 effective = min_conf - margin
    return max(floor + margin, round(eff + margin, 3))


def recommend_h_ratio(h_ratios: list[float], *, ratio: float, floor: float = 0.28) -> float:
    if not h_ratios:
        return floor
    return max(floor, round(min(h_ratios) * ratio, 3))


def run_samples(
    *,
    n_frames: int,
    interval_sec: float,
    width: int,
    height: int,
    obstacle_cfg: dict,
    score_margin: float,
    tros_fallback: bool = True,
    save_dir: Path | None = None,
) -> tuple[list[SampleRow], dict[str, ClassStats], Path | None]:
    daemon = YoloBpuDaemon()
    set_daemon(daemon)
    cap = V4L2MjpegCapture(width=width, height=height)
    rows: list[SampleRow] = []
    by_class: dict[str, ClassStats] = {c: ClassStats() for c in mapped_class_names(obstacle_cfg)}
    best_frame = None
    best_score = -1.0
    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)

    print(f">>> 多帧采样 n={n_frames} interval={interval_sec}s  tros_fallback={tros_fallback}")
    for i in range(n_frames):
        t0 = time.monotonic()
        frame = cap.read(timeout_sec=8)
        cap_ms = float(getattr(cap, "last_capture_ms", 0.0))
        if frame is None:
            print(f"  [{i+1}/{n_frames}] 采帧失败")
            rows.append(SampleRow(i + 1, 0.0, cap_ms, 0))
            time.sleep(interval_sec)
            continue

        frame_path = None
        if save_dir:
            frame_path = save_dir / f"frame_{i+1:02d}.jpg"
            cv2.imwrite(str(frame_path), frame)

        t1 = time.monotonic()
        res = daemon.detect_bgr(frame)
        latency_ms = (time.monotonic() - t1) * 1000.0
        backend = "bpu"
        dets = list(res.all_detections or [])

        if not dets and tros_fallback and frame_path is not None:
            t2 = time.monotonic()
            tros = run_tros_yolo_on_image(frame_path, timeout_sec=60)
            latency_ms = (time.monotonic() - t2) * 1000.0
            dets = list(tros.all_detections or [])
            backend = "tros"

        hits = filter_obstacle_hits(
            [d[0] for d in dets],
            [d[1] for d in dets],
            [d[2] for d in dets],
            obstacle_cfg,
            score_margin=0.0,
        )
        best = pick_best_obstacle_hit(hits, obstacle_cfg)
        raw_best = pick_best_raw_hit(dets, obstacle_cfg)
        if best is None and raw_best is not None:
            cls, score, bbox = raw_best
            from obstacle_yolo import ObstacleHit

            best = ObstacleHit(
                coco_class=cls,
                display_name=str(obstacle_cfg.get("display_name", "纸盒")),
                score=score,
                bbox=bbox,
            )
        row = SampleRow(i + 1, latency_ms, cap_ms, len(dets), backend=backend)
        if best:
            feat = bbox_features(best.bbox, frame_width=width, frame_height=height)
            row.hit_class = best.coco_class
            row.hit_score = best.score
            row.h_ratio = feat["h_ratio"]
            row.offset_x = feat["offset_x"]
            row.area_ratio = feat["area_ratio"]
            row.bbox = list(best.bbox)
            row.would_trigger = obstacle_triggers(
                best,
                obstacle_cfg,
                confirm_streak=1,
                score_margin=score_margin,
                frame_width=width,
                frame_height=height,
            )
            st = by_class.setdefault(best.coco_class, ClassStats())
            st.scores.append(best.score)
            st.h_ratios.append(feat["h_ratio"])
            st.offsets.append(feat["offset_x"])
            if best.score > best_score:
                best_score = best.score
                best_frame = frame.copy()
            print(
                f"  [{i+1}/{n_frames}] [{backend}] {best.coco_class} score={best.score:.3f} "
                f"h={feat['h_ratio']:.3f} offset={feat['offset_x']:+.2f} "
                f"触发={row.would_trigger} infer={latency_ms:.0f}ms"
            )
        else:
            top = sorted(dets, key=lambda x: x[1], reverse=True)[:3]
            top_s = ", ".join(f"{c}:{s:.2f}" for c, s, _ in top) if top else "(空)"
            print(
                f"  [{i+1}/{n_frames}] [{backend}] 无纸盒映射命中  raw=[{top_s}] "
                f"infer={latency_ms:.0f}ms"
            )
        rows.append(row)
        elapsed = time.monotonic() - t0
        sleep_left = interval_sec - elapsed
        if sleep_left > 0 and i + 1 < n_frames:
            time.sleep(sleep_left)

    out_img = None
    if best_frame is not None:
        out_dir = CAMERA_ROOT / "output"
        out_dir.mkdir(parents=True, exist_ok=True)
        out_img = out_dir / "obstacle_calib_live.jpg"
        cv2.imwrite(str(out_img), best_frame)
        print(f"[OK] 最佳帧已保存: {out_img} (score={best_score:.3f})")

    daemon.stop()
    set_daemon(None)
    return rows, by_class, out_img


def collect_mapped_hits(
    dets: list[tuple[str, float, tuple[int, int, int, int]]],
    obstacle_cfg: dict,
) -> list[tuple[str, float, tuple[int, int, int, int]]]:
    """标定阶段：收集映射类原始检测，不受当前 min_confidence 过滤。"""
    names = set(mapped_class_names(obstacle_cfg))
    out = [(c, s, bb) for c, s, bb in dets if c in names and s > 0]
    order = mapped_class_names(obstacle_cfg)

    def rank(item: tuple[str, float, tuple]) -> tuple:
        cls, score, _ = item
        try:
            pri = order.index(cls)
        except ValueError:
            pri = 99
        return (pri, -score)

    out.sort(key=rank)
    return out


def pick_best_raw_hit(
    dets: list[tuple[str, float, tuple[int, int, int, int]]],
    obstacle_cfg: dict,
) -> tuple[str, float, tuple[int, int, int, int]] | None:
    hits = collect_mapped_hits(dets, obstacle_cfg)
    if not hits:
        return None
    cls, score, bbox = hits[0]
    return cls, score, bbox


def pick_primary_class(by_class: dict[str, ClassStats]) -> str | None:
    ranked = sorted(
        ((cls, st.n, max(st.scores) if st.scores else 0.0) for cls, st in by_class.items()),
        key=lambda x: (x[1], x[2]),
        reverse=True,
    )
    for cls, n, _ in ranked:
        if n > 0:
            return cls
    return None


def apply_calibration(
    cfg: dict,
    *,
    by_class: dict[str, ClassStats],
    primary: str,
    score_margin: float,
    score_ratio: float,
    h_ratio: float,
    max_offset_x: float | None,
) -> dict:
    cfg = dict(cfg)
    rules = dict(cfg.get("obstacle_classes") or {})
    st = by_class.get(primary)
    if st and st.scores:
        rec = recommend_threshold(
            st.scores, score_ratio=score_ratio, margin=score_margin
        )
        rules[primary] = dict(rules.get(primary) or {})
        rules[primary]["min_confidence"] = rec
        rules[primary]["note"] = (
            f"{date.today().isoformat()} live BPU 标定 n={st.n} "
            f"score={st.summary()['score_min']:.3f}~{st.summary()['score_max']:.3f}"
        )
    for cls, cst in by_class.items():
        if cls == primary or not cst.scores:
            continue
        rec = recommend_threshold(
            cst.scores, score_ratio=score_ratio, margin=score_margin, floor=0.15
        )
        rules[cls] = dict(rules.get(cls) or {})
        rules[cls]["min_confidence"] = rec

    cfg["obstacle_classes"] = rules
    cfg["primary_class"] = primary
    backups = [c for c in mapped_class_names(cfg) if c != primary and by_class.get(c, ClassStats()).n > 0]
    cfg["backup_classes"] = backups

    pos = dict(cfg.get("position") or {})
    all_h = [h for st in by_class.values() for h in st.h_ratios]
    if all_h:
        pos["min_h_ratio"] = recommend_h_ratio(all_h, ratio=h_ratio)
    if max_offset_x is not None:
        pos["max_offset_x"] = max_offset_x
    cfg["position"] = pos

    confirm = dict(cfg.get("confirm") or {})
    if st and st.scores:
        confirm["strong_hit_score"] = round(max(st.scores) * 0.85, 3)
    cfg["confirm"] = confirm

    cal = dict(cfg.get("calibration") or {})
    cal["captured_at"] = date.today().isoformat()
    cal["notes"] = f"live BPU 多帧标定 primary={primary} n={st.n if st else 0}"
    if st and st.scores:
        cal["detections"] = [
            {
                "coco_class": primary,
                "score": round(statistics.mean(st.scores), 6),
                "score_min": round(min(st.scores), 6),
                "score_max": round(max(st.scores), 6),
                "h_ratio": round(statistics.mean(st.h_ratios), 3),
                "offset_x": round(statistics.mean(st.offsets), 3),
            }
        ]
    cfg["calibration"] = cal
    return cfg


def main() -> int:
    p = argparse.ArgumentParser(description="纸盒障碍物 live 多帧标定（BPU daemon）")
    p.add_argument("--config", type=Path, default=CAMERA_ROOT / "config" / "yolo_obstacle.yaml")
    p.add_argument("--master-config", type=Path, default=CAMERA_ROOT / "config" / "vision_behaviors.yaml")
    p.add_argument("--frames", type=int, default=12, help="采样帧数")
    p.add_argument("--interval", type=float, default=0.45, help="帧间隔秒")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--score-ratio", type=float, default=0.88, help="min_conf 相对最低 score 比例")
    p.add_argument("--h-ratio", type=float, default=0.92, help="min_h_ratio 相对最低 h 比例")
    p.add_argument("--no-tros-fallback", action="store_true", help="BPU 空帧时不跑 TROS")
    p.add_argument("--save-dir", type=Path, default=CAMERA_ROOT / "output" / "obstacle_calib_frames")
    p.add_argument("--write", action="store_true", help="写回 yolo_obstacle.yaml")
    p.add_argument("--json-out", type=Path, default=CAMERA_ROOT / "output" / "obstacle_calib_report.json")
    args = p.parse_args()

    master = yaml.safe_load(open(args.master_config, encoding="utf-8"))
    margin = float(
        master.get("behaviors", {}).get("obstacle", {}).get("detection_score_margin", 0.06)
    )
    obstacle_cfg = load_obstacle_config(args.config)

    rclpy.init()
    try:
        rows, by_class, img = run_samples(
            n_frames=args.frames,
            interval_sec=args.interval,
            width=args.width,
            height=args.height,
            obstacle_cfg=obstacle_cfg,
            score_margin=margin,
            tros_fallback=not args.no_tros_fallback,
            save_dir=args.save_dir,
        )
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    hit_n = sum(1 for r in rows if r.hit_class)
    primary = pick_primary_class(by_class)
    print("\n=== 采样汇总 ===")
    print(f"总帧数={len(rows)}  命中帧={hit_n}  空帧={len(rows)-hit_n}")
    for cls in mapped_class_names(obstacle_cfg):
        st = by_class.get(cls, ClassStats())
        if st.n:
            s = st.summary()
            eff = effective_obstacle_thresh(cls, obstacle_cfg, margin)
            rec = recommend_threshold(st.scores, score_ratio=args.score_ratio, margin=margin)
            print(
                f"  {cls}: n={s['n']} score={s['score_min']:.3f}~{s['score_max']:.3f} "
                f"(mean={s['score_mean']:.3f} σ={s['score_stdev']:.3f})  "
                f"h={s['h_min']:.3f}~mean {s['h_mean']:.3f}  "
                f"|offset|≤{s['offset_abs_max']:.2f}  "
                f"当前有效阈≥{eff:.2f}  建议min_conf={rec:.3f}"
            )

    if primary is None:
        print("\n[FAIL] 全部帧无纸盒映射命中。请确认：")
        print("  1) 已 Ctrl+C 停掉 run 节点（避免抢摄像头）")
        print("  2) 纸盒在画面正前方、占高度 40%+")
        print("  3) 可再试: bash .../run_vision_behavior_test.sh detect-tros（TROS 对照）")
        return 1

    all_h = [h for st in by_class.values() for h in st.h_ratios]
    all_off = [abs(o) for st in by_class.values() for o in st.offsets]
    rec_h = recommend_h_ratio(all_h, ratio=args.h_ratio) if all_h else 0.42
    rec_off = min(0.45, round(max(all_off) + 0.08, 2)) if all_off else 0.40

    new_cfg = apply_calibration(
        obstacle_cfg,
        by_class=by_class,
        primary=primary,
        score_margin=margin,
        score_ratio=args.score_ratio,
        h_ratio=args.h_ratio,
        max_offset_x=rec_off,
    )

    print(f"\n=== 建议 primary_class={primary} ===")
    for cls in mapped_class_names(new_cfg):
        mc = (new_cfg.get("obstacle_classes") or {}).get(cls, {}).get("min_confidence")
        if mc is not None:
            eff = effective_obstacle_thresh(cls, new_cfg, margin)
            print(f"  {cls}: min_confidence={mc}  → 有效阈≥{eff:.2f}")
    print(f"  position.min_h_ratio={new_cfg['position']['min_h_ratio']}")
    print(f"  position.max_offset_x={new_cfg['position']['max_offset_x']}")
    print(f"  confirm.strong_hit_score={new_cfg['confirm']['strong_hit_score']}")

    report = {
        "samples": [r.__dict__ for r in rows],
        "by_class": {k: v.summary() for k, v in by_class.items() if v.n},
        "primary_class": primary,
        "recommended": {
            "obstacle_classes": new_cfg.get("obstacle_classes"),
            "position": new_cfg.get("position"),
            "confirm": new_cfg.get("confirm"),
            "primary_class": primary,
            "backup_classes": new_cfg.get("backup_classes"),
        },
        "image": str(img) if img else None,
        "score_margin": margin,
    }
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n[OK] 报告: {args.json_out}")

    if args.write:
        with open(args.config, "w", encoding="utf-8") as f:
            yaml.dump(new_cfg, f, allow_unicode=True, sort_keys=False, default_flow_style=False)
        print(f"[OK] 已写回: {args.config}")
    else:
        print("\n确认无误后加 --write 写回配置")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
