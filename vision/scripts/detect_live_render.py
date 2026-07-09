#!/usr/bin/env python3
"""拍一帧（或读图片）→ TROS 原厂 YOLO → render_feedback 框图 + 终端数据。"""

from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

import cv2
import rclpy

CAMERA_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(SCRIPTS_ROOT))

from capture_util import V4L2MjpegCapture  # noqa: E402
from obstacle_yolo import ObstacleHit, load_obstacle_config, mapped_class_names  # noqa: E402
from trash_bottle_yolo import (  # noqa: E402
    load_trash_bottle_config,
    run_tros_yolo_on_image,
)
from vision_detect import (  # noqa: E402
    filter_obstacle_hits,
    load_vision_behaviors_config,
    obstacle_trigger_reason,
)
from yolo_test_frame_sink import DEFAULT_DIR as YOLO_TEST_DIR  # noqa: E402
from yolo_test_frame_sink import archive_tros_render, clear_yolo_test_frames  # noqa: E402

DEFAULT_RAW = Path("/tmp/obstacle_live_test.jpg")
DEFAULT_RENDER = YOLO_TEST_DIR / "detect_boxed_tros.jpeg"
DEFAULT_WORK = Path("/tmp/tros_yolo_detect_boxed")


def _load_frame(args: argparse.Namespace):
    if args.image is not None:
        path = args.image.expanduser().resolve()
        frame = cv2.imread(str(path))
        if frame is None:
            raise SystemExit(f"[FAIL] 无法读取图片: {path}")
        return frame, f"file:{path}"
    cap = V4L2MjpegCapture()
    print(">>> 采帧中（请先 Ctrl+C 停掉 run 节点；纸盒/瓶子放正前方）...")
    frame = cap.read(timeout_sec=8)
    if frame is None:
        raise SystemExit("[FAIL] 采帧失败：摄像头被占用或 USB 异常")
    print(f"[OK] 采帧 {cap.last_capture_ms:.0f}ms")
    return frame, "live"


def main() -> int:
    parser = argparse.ArgumentParser(description="TROS 原厂 YOLO 检测 + render_feedback 框图")
    parser.add_argument("--master-config", type=Path, default=CAMERA_ROOT / "config" / "vision_behaviors.yaml")
    parser.add_argument("--image", type=Path, default=None, help="离线图片（默认摄像头 live 采帧）")
    parser.add_argument("--raw-out", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--render-out", type=Path, default=DEFAULT_RENDER)
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK)
    parser.add_argument(
        "--keep-frames",
        action="store_true",
        help="不清空 output/yolo_test_frames",
    )
    args = parser.parse_args()

    master = load_vision_behaviors_config(args.master_config)
    root = CAMERA_ROOT
    beh = master.get("behaviors", {})
    bottle_cfg = load_trash_bottle_config(root / beh.get("bottle", {}).get("config", "config/yolo_trash_bottle.yaml"))
    obstacle_cfg = load_obstacle_config(root / beh.get("obstacle", {}).get("config", "config/yolo_obstacle.yaml"))
    margin = float(beh.get("obstacle", {}).get("detection_score_margin", 0.0))

    if not args.keep_frames:
        cleared = clear_yolo_test_frames(args.render_out.parent)
        print(f"[OK] 已清空 YOLO 测试框图目录: {cleared}")

    rclpy.init()
    try:
        frame, src = _load_frame(args)
        cv2.imwrite(str(args.raw_out), frame)
        print(f"[OK] 原图: {args.raw_out}  ({src})")

        args.work_dir.mkdir(parents=True, exist_ok=True)
        stale = args.work_dir / "render_feedback_0_0.jpeg"
        if stale.is_file():
            stale.unlink()

        print(">>> 启动 TROS 原厂 YOLO（dnn_node_example_feedback，约 8~15s）...")
        t0 = time.time()
        det = run_tros_yolo_on_image(
            args.raw_out, work_dir=args.work_dir, timeout_sec=90, verbose=True
        )

        render_src = args.work_dir / "render_feedback_0_0.jpeg"
        if render_src.is_file() and render_src.stat().st_mtime >= t0 - 1.0:
            args.render_out.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(render_src, args.render_out)
            archive_tros_render(
                render_src,
                output_dir=args.render_out.parent,
                seq=1,
                phase="detect-boxed",
                tag="snapshot",
                latency_ms=det.latency_ms,
            )
            print(f"[OK] 原厂框图: {args.render_out}")
            print(f"[OK] 存档: {args.render_out.parent}/00001_detect-boxed_snapshot_*_tros.jpeg")
        else:
            print(f"[WARN] 未找到 TROS 原厂渲染 {render_src}")

        dets = list(det.all_detections or [])
        print(f"\n=== TROS 原厂检测 {det.latency_ms:.0f}ms | 检出 {len(dets)} 个目标 ===")
        if not dets:
            print("（无检测框 — 原厂框图 = 纯原图，不会有框和标签）")
        else:
            print(f"{'#':>2}  {'class':<14} {'score':>6}  {'bbox [x1,y1,x2,y2]':<28}  说明")
            print("-" * 72)
            for i, (cls, score, bbox) in enumerate(
                sorted(dets, key=lambda d: d[1], reverse=True), start=1
            ):
                note = ""
                if cls in (obstacle_cfg.get("obstacle_classes") or {}):
                    note = obstacle_trigger_reason(
                        ObstacleHit(cls, str(obstacle_cfg.get("display_name", "纸盒")), score, bbox),
                        obstacle_cfg,
                        margin,
                    )
                elif cls == "bottle":
                    note = f"触发阈值>={bottle_cfg['confidence']['min_score']}"
                print(f"{i:2d}  {cls:<14} {score:6.3f}  {str(list(bbox)):<28}  {note}")

        print("\n--- 汇总 ---")
        print(f"bottle: score={det.bottle_score:.3f}  阈值>={bottle_cfg['confidence']['min_score']}")
        names = [d[0] for d in dets]
        scores = [d[1] for d in dets]
        bboxes = [d[2] for d in dets]
        hits = filter_obstacle_hits(names, scores, bboxes, obstacle_cfg, score_margin=margin)
        if hits:
            best = max(hits, key=lambda h: h.score)
            print(f"纸盒: {best.coco_class} score={best.score:.3f}  → {obstacle_trigger_reason(best, obstacle_cfg, margin)}")
        else:
            print(f"纸盒: 无映射类命中（{'/'.join(mapped_class_names(obstacle_cfg))}）")
        print("\n框图与 detect-tros 同源: dnn_node_example_feedback → render_feedback_0_0.jpeg")
        print(f"查看: {args.render_out}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
