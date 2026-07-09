#!/usr/bin/env python3
"""检查纸盒参考图库：张数、互比相似度、与 yolo_obstacle.yaml 配置是否一致。"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from obstacle_ref_match import ObstacleRefMatcher, combined_similarity, _prep_gray  # noqa: E402
from obstacle_yolo import load_obstacle_config  # noqa: E402


def main() -> int:
    cfg_path = CAMERA_ROOT / "config" / "yolo_obstacle.yaml"
    cfg = load_obstacle_config(cfg_path)
    ref_cfg = cfg.get("ref_match") or {}
    rel = str(ref_cfg.get("frames_dir", "output/obstacle_ref_library"))
    lib_dir = (CAMERA_ROOT / rel).resolve()
    min_sim = float(ref_cfg.get("min_similarity", 0.85))

    paths = sorted(lib_dir.glob("*.jpg")) + sorted(lib_dir.glob("*.jpeg"))
    print(f"=== 纸盒参考图库 ===")
    print(f"配置: {cfg_path.name}  frames_dir={rel}")
    print(f"路径: {lib_dir}")
    print(f"张数: {len(paths)}  触发阈值 min_similarity={min_sim:.2f}")
    if not paths:
        print("[FAIL] 目录为空，请先 capture-ref 拍照")
        return 1

    w, h = ref_cfg.get("size", [160, 120])
    size = (int(w), int(h))
    grays: list[tuple[str, object]] = []
    for p in paths:
        bgr = cv2.imread(str(p))
        if bgr is None:
            print(f"  [SKIP] 无法读取 {p.name}")
            continue
        grays.append((p.name, _prep_gray(bgr, size)))

    if len(grays) < 2:
        print("[OK] 仅 1 张，无需互比")
        return 0

    sims = []
    for i, (na, ga) in enumerate(grays):
        for j, (nb, gb) in enumerate(grays):
            if j <= i:
                continue
            s = combined_similarity(ga, gb)
            sims.append(s)
            if s < min_sim:
                print(f"  互比偏低 {na} ↔ {nb}: {s:.3f}")

    if sims:
        print(f"\n互比 sim: min={min(sims):.3f}  mean={sum(sims)/len(sims):.3f}  max={max(sims):.3f}")
        if min(sims) >= min_sim:
            print(f"[OK] 全部互比 ≥ {min_sim:.2f}，库内一致性良好")
        else:
            print(f"[WARN] 部分互比 < {min_sim:.2f}，差异过大的角度建议重拍或删除")

    matcher = ObstacleRefMatcher(cfg, camera_root=CAMERA_ROOT)
    print(f"\nObstacleRefMatcher: enabled={matcher.enabled}  refs={matcher.ref_count}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
