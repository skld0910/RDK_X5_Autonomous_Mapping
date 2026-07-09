#!/usr/bin/env python3
"""TROS 原厂 YOLO — dnn_node_example_feedback 渲染框图 render_feedback_0_0.jpeg。"""

from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

CAMERA_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(SCRIPTS_ROOT))

from obstacle_yolo import ObstacleHit, load_obstacle_config, mapped_class_names, pick_best_obstacle_hit  # noqa: E402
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

DEFAULT_RAW = Path("/root/workspace/camera/output/obstacle_live_test.jpg")
DEFAULT_RENDER = Path("/root/workspace/camera/output/render_feedback_0_0.jpeg")
DEFAULT_WORK = Path("/tmp/tros_yolo_render")
OUTPUT_DIR = Path("/root/workspace/camera/output")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="TROS 原厂 YOLO feedback → render_feedback_0_0.jpeg + 检测数据"
    )
    parser.add_argument("--image", type=Path, default=None, help="离线图片（默认摄像头 live）")
    parser.add_argument("--raw-out", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--render-out", type=Path, default=DEFAULT_RENDER)
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK)
    parser.add_argument(
        "--master-config",
        type=Path,
        default=CAMERA_ROOT / "config" / "vision_behaviors.yaml",
    )
    args = parser.parse_args()
    args.raw_out.parent.mkdir(parents=True, exist_ok=True)
    args.render_out.parent.mkdir(parents=True, exist_ok=True)

    master = load_vision_behaviors_config(args.master_config)
    beh = master.get("behaviors", {})
    obstacle_cfg = load_obstacle_config(
        CAMERA_ROOT / beh.get("obstacle", {}).get("config", "config/yolo_obstacle.yaml")
    )
    bottle_cfg = load_trash_bottle_config(
        CAMERA_ROOT / beh.get("bottle", {}).get("config", "config/yolo_trash_bottle.yaml")
    )
    margin = float(beh.get("obstacle", {}).get("detection_score_margin", 0.0))

    if args.image is not None:
        img_path = args.image.expanduser().resolve()
        if not img_path.is_file():
            raise SystemExit(f"[FAIL] 图片不存在: {img_path}")
        if img_path.resolve() != args.raw_out.resolve():
            shutil.copy2(img_path, args.raw_out)
        print(f"[OK] 输入图: {img_path}")
    else:
        print(">>> 采帧中（camera_check.sh，请先 Ctrl+C 停掉 run 节点）...")
        OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        import subprocess

        check_sh = SCRIPTS_ROOT / "camera_check.sh"
        proc = subprocess.run(
            ["bash", str(check_sh), str(args.raw_out)],
            capture_output=True,
            text=True,
        )
        if proc.returncode != 0 or not args.raw_out.is_file():
            print(proc.stdout)
            print(proc.stderr)
            raise SystemExit("[FAIL] 采帧失败，见上方 camera_check 输出")
        print(proc.stdout.strip())
        img_path = args.raw_out
        # 同步一份到 /tmp 供 TROS 历史路径习惯
        tmp_copy = Path("/tmp/obstacle_live_test.jpg")
        if tmp_copy.resolve() != args.raw_out.resolve():
            shutil.copy2(args.raw_out, tmp_copy)
        print(f"[OK] 原图: {args.raw_out}")

    args.work_dir.mkdir(parents=True, exist_ok=True)
    stale_render = args.work_dir / "render_feedback_0_0.jpeg"
    if stale_render.is_file():
        stale_render.unlink()

    print(">>> 启动 TROS 原厂 YOLO（dnn_node_example_feedback，约 8~15s）...")
    t0 = time.time()
    det = run_tros_yolo_on_image(
        img_path, work_dir=args.work_dir, timeout_sec=90, verbose=True
    )

    render_src = args.work_dir / "render_feedback_0_0.jpeg"
    if render_src.is_file() and render_src.stat().st_mtime >= t0 - 1.0:
        shutil.copy2(render_src, args.render_out)
        YOLO_TEST_DIR.mkdir(parents=True, exist_ok=True)
        tros_archive = YOLO_TEST_DIR / f"00001_detect-tros_snapshot_{int(det.latency_ms):03d}ms_tros.jpeg"
        shutil.copy2(render_src, tros_archive)
        print(f"\n[OK] 原厂框图: {args.render_out}  ({render_src.stat().st_size} bytes)")
        print(f"[OK] 存档: {tros_archive}")
        print(f"[OK] 也在 Cursor 可打开: {args.render_out.resolve()}")
    else:
        print(f"\n[WARN] 未找到有效渲染文件 {render_src}")

    names = [d[0] for d in det.all_detections]
    scores = [d[1] for d in det.all_detections]
    bboxes = [d[2] for d in det.all_detections]
    hits = filter_obstacle_hits(names, scores, bboxes, obstacle_cfg, score_margin=margin)

    print(f"\n=== TROS 原厂检测 {det.latency_ms:.0f}ms | {len(det.all_detections)} 个目标 ===")
    if not det.all_detections:
        print("（无检测 — 原厂框图 = 纯原图，不会有框和标签）")
        print("\n*** 本帧 YOLO 未检出任何目标 ***")
        print("请调整后再跑 detect-tros：")
        print("  · 纸箱再靠近，占画面高度 60%+")
        print("  · 正中对准摄像头，移开旁边椅子")
        print("  · 避免顶部强逆光（画面发白）")
        print(f"  · 先确认原图正常: {args.raw_out}")
    else:
        print(f"{'#':>2}  {'class':<14} {'score':>6}  {'bbox [x1,y1,x2,y2]':<28}  说明")
        print("-" * 72)
        for i, (cls, score, bbox) in enumerate(
            sorted(det.all_detections, key=lambda d: d[1], reverse=True), start=1
        ):
            note = ""
            if cls in (obstacle_cfg.get("obstacle_classes") or {}):
                note = obstacle_trigger_reason(
                    ObstacleHit(cls, str(obstacle_cfg.get("display_name", "纸盒")), score, bbox),
                    obstacle_cfg,
                    margin,
                )
            elif cls == "bottle":
                note = f"阈值>={bottle_cfg['confidence']['min_score']}"
            print(f"{i:2d}  {cls:<14} {score:6.3f}  {str(list(bbox)):<28}  {note}")

    print("\n--- 纸盒汇总 ---")
    best = pick_best_obstacle_hit(hits, obstacle_cfg)
    if best:
        print(f"最佳: {best.coco_class} score={best.score:.3f}  → {obstacle_cfg['display_name']}")
        print(f"触发: {obstacle_trigger_reason(best, obstacle_cfg, margin)}")
        print(f"\n[OK] 原厂框图应有 COCO 标签框，请查看: {args.render_out}")
    else:
        print(f"无映射类命中（{'/'.join(mapped_class_names(obstacle_cfg))}）")
        if det.all_detections:
            print("（有其他类检出，但不属于纸盒映射）")
    return 1 if not det.all_detections else 0


if __name__ == "__main__":
    raise SystemExit(main())
