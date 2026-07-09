#!/usr/bin/env python3
"""将 YOLO 误识别的 refrigerator 重标注为「纸盒」，并验证障碍物映射。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from obstacle_yolo import (  # noqa: E402
    has_obstacle,
    is_obstacle_class,
    load_obstacle_config,
    relabel_from_calibration,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="YOLO 障碍物重标注（refrigerator → 纸盒）")
    parser.add_argument(
        "--config",
        type=Path,
        default=CAMERA_ROOT / "config" / "yolo_obstacle.yaml",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path.home() / "data" / "results" / "d7" / "obstacle_box_labeled.jpg",
    )
    args = parser.parse_args()

    cfg = load_obstacle_config(args.config)
    cal = cfg["calibration"]
    det = cal["detections"][0]
    coco = str(det["coco_class"])
    score = float(det["score"])

    print("=== YOLO 障碍物映射 ===")
    print(f"显示名: {cfg['display_name']}")
    print(f"标定检测: {coco} score={score:.3f}")
    print(f"映射为障碍物: {is_obstacle_class(coco, score, cfg)}")
    print(f"has_obstacle(['{coco}'], [{score}]): {has_obstacle([coco], [score], cfg)}")

    out = relabel_from_calibration(cfg, args.out)
    print(f"\n[OK] 已保存重标注图: {out}")
    print("后续判定: YOLO 检出 refrigerator/suitcase/book 且置信度达标 → 视为遇到纸盒障碍")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
