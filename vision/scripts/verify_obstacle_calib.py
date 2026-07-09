#!/usr/bin/env python3
"""用新阈值复测标定帧（BPU daemon）。"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import rclpy

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from obstacle_yolo import load_obstacle_config  # noqa: E402
from trash_bottle_yolo import set_daemon  # noqa: E402
from vision_detect import detect_frame, obstacle_trigger_reason, obstacle_triggers  # noqa: E402
from yolo_bpu_daemon import YoloBpuDaemon  # noqa: E402


def main() -> int:
    cfg = load_obstacle_config(CAMERA_ROOT / "config" / "yolo_obstacle.yaml")
    margin = 0.06
    frame_dir = (CAMERA_ROOT / str((cfg.get("ref_match") or {}).get("frames_dir", "output/obstacle_ref_library"))).resolve()
    frames = sorted(frame_dir.glob("frame_*.jpg"))
    if not frames:
        print(f"[FAIL] 无标定帧: {frame_dir}")
        return 1

    rclpy.init()
    daemon = YoloBpuDaemon()
    set_daemon(daemon)
    print("=== BPU 复测（新 yolo_obstacle.yaml）===")
    hit_n = 0
    trig_n = 0
    for p in frames:
        img = cv2.imread(str(p))
        fr = detect_frame(img, obstacle_cfg=cfg, score_margin=margin)
        hit = fr.obstacle
        if hit:
            hit_n += 1
            ok = obstacle_triggers(hit, cfg, confirm_streak=1, score_margin=margin)
            if ok:
                trig_n += 1
            why = obstacle_trigger_reason(hit, cfg, margin)
            print(f"  {p.name}: {hit.coco_class} {hit.score:.3f}  触发={ok}  ({why})")
        else:
            top = sorted(fr.bottle.all_detections, key=lambda x: -x[1])[:3]
            raw = ", ".join(f"{c}:{s:.2f}" for c, s, _ in top) if top else "(空)"
            print(f"  {p.name}: 无命中  raw=[{raw}]")
    print(f"\n汇总: 命中 {hit_n}/{len(frames)}  可触发 {trig_n}/{len(frames)}")
    daemon.stop()
    set_daemon(None)
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
