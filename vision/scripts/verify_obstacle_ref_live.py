#!/usr/bin/env python3
"""验证参考图兜底：库内回放 + 可选 live 采帧，检查 sim 是否 ≥ min_similarity。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from capture_util import open_fast_capture  # noqa: E402
from obstacle_ref_match import ObstacleRefMatcher  # noqa: E402
from obstacle_yolo import load_obstacle_config  # noqa: E402


def _load_cfg():
    cfg_path = CAMERA_ROOT / "config" / "yolo_obstacle.yaml"
    cfg = load_obstacle_config(cfg_path)
    ref_cfg = cfg.get("ref_match") or {}
    rel = str(ref_cfg.get("frames_dir", "output/obstacle_ref_library"))
    lib_dir = (CAMERA_ROOT / rel).resolve()
    min_sim = float(ref_cfg.get("min_similarity", 0.85))
    return cfg, lib_dir, min_sim


def verify_replay(matcher: ObstacleRefMatcher, lib_dir: Path, min_sim: float) -> int:
    paths = sorted(lib_dir.glob("*.jpg")) + sorted(lib_dir.glob("*.jpeg"))
    print("=== 库内回放（每张图 vs 全库取最高 sim）===")
    print(f"阈值 min_similarity={min_sim:.2f}  张数={len(paths)}\n")

    ok_n = 0
    fail: list[tuple[str, float, str]] = []
    for p in paths:
        bgr = cv2.imread(str(p))
        if bgr is None:
            print(f"  [SKIP] {p.name}")
            continue
        r = matcher.match(bgr)
        trig = "✓触发" if r.similarity >= min_sim else "✗未达"
        print(
            f"  {p.name}: sim={r.similarity:.3f}  best={r.best_name}  "
            f"zoom={r.best_zoom:.1f}x  {trig}  ({r.latency_ms:.0f}ms)"
        )
        if r.similarity >= min_sim:
            ok_n += 1
        else:
            fail.append((p.name, r.similarity, r.best_name))

    print(f"\n汇总: {ok_n}/{len(paths)} 张 ≥ {min_sim:.2f}")
    if fail:
        print("[WARN] 未达阈值的参考图（触发位可能不一致，建议重拍或删除）:")
        for name, sim, best in fail:
            print(f"  {name}: sim={sim:.3f} (best={best})")
        return 1
    print("[OK] 库内全部达标，参考图兜底可用")
    return 0


def verify_live(matcher: ObstacleRefMatcher, min_sim: float, width: int, height: int) -> int:
    print("\n=== Live 采帧验证（纸盒放触发位，YOLO 未命中场景）===")
    print("注意: 请先停掉 run / run-obstacle\n")
    cap = open_fast_capture(width=width, height=height, pipeline=False)
    try:
        cap.warmup(2)
        frame = cap.read(timeout_sec=8)
        if frame is None:
            print("[FAIL] 采帧失败")
            return 1
        out = CAMERA_ROOT / "output" / "obstacle_ref_live_test.jpg"
        cv2.imwrite(str(out), frame)
        r = matcher.match(frame)
        trig = r.similarity >= min_sim
        print(f"  已保存: {out}")
        print(f"  cap={cap.last_capture_ms:.0f}ms")
        print(f"  ref_sim={r.similarity:.3f}  best={r.best_name}  zoom={r.best_zoom:.1f}x")
        print(f"  阈值≥{min_sim:.2f}  → {'✓ 会触发纸盒绕障（YOLO未命中时）' if trig else '✗ 不会触发'}")
        return 0 if trig else 1
    finally:
        cap.close()


def main() -> int:
    p = argparse.ArgumentParser(description="纸盒参考图兜底验证")
    p.add_argument("--live", action="store_true", help="额外采一帧 live 验证")
    p.add_argument("--live-only", action="store_true", help="仅 live，不做库内回放")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    args = p.parse_args()

    cfg, lib_dir, min_sim = _load_cfg()
    if not lib_dir.is_dir() or not any(lib_dir.glob("*.jpg")):
        print(f"[FAIL] 参考库为空: {lib_dir}")
        return 1

    matcher = ObstacleRefMatcher(cfg, camera_root=CAMERA_ROOT)
    if not matcher.enabled or matcher.ref_count == 0:
        print("[FAIL] ObstacleRefMatcher 未加载参考图")
        return 1

    rc = 0
    if not args.live_only:
        rc = verify_replay(matcher, lib_dir, min_sim)
    if args.live or args.live_only:
        live_rc = verify_live(matcher, min_sim, args.width, args.height)
        rc = rc or live_rc
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
