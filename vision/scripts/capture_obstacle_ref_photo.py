#!/usr/bin/env python3
"""纸盒参考图库 — 多角度拍照，供 obstacle_ref_match 逐张比对。"""

from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

import cv2

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from capture_util import open_fast_capture  # noqa: E402
from obstacle_ref_match import ObstacleRefMatcher  # noqa: E402
from obstacle_yolo import load_obstacle_config  # noqa: E402

DEFAULT_DIR = CAMERA_ROOT / "output" / "obstacle_ref_library"
OLD_DIR = CAMERA_ROOT / "output" / "obstacle_calib_frames"


def _next_ref_path(out_dir: Path, note: str = "") -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    existing = sorted(out_dir.glob("ref_*.jpg")) + sorted(out_dir.glob("ref_*.jpeg"))
    max_n = 0
    for p in existing:
        m = re.match(r"ref_(\d+)", p.stem)
        if m:
            max_n = max(max_n, int(m.group(1)))
    suffix = f"_{note}" if note else ""
    return out_dir / f"ref_{max_n + 1:03d}{suffix}.jpg"


def _list_refs(out_dir: Path) -> list[Path]:
    if not out_dir.is_dir():
        return []
    return sorted(out_dir.glob("*.jpg")) + sorted(out_dir.glob("*.jpeg"))


def init_from_old(out_dir: Path) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    if not OLD_DIR.is_dir():
        print(f"[WARN] 旧目录不存在: {OLD_DIR}")
        return 0
    n = 0
    for src in sorted(OLD_DIR.glob("*.jpg")) + sorted(OLD_DIR.glob("*.jpeg")):
        dst = out_dir / f"ref_{n + 1:03d}_from_calib.jpg"
        if dst.exists():
            continue
        frame = cv2.imread(str(src))
        if frame is None:
            continue
        cv2.imwrite(str(dst), frame)
        print(f"  复制 {src.name} → {dst.name}")
        n += 1
    return n


def capture_one(
    cap,
    out_dir: Path,
    *,
    note: str = "",
    matcher: ObstacleRefMatcher | None = None,
) -> Path | None:
    frame = cap.read(timeout_sec=8)
    if frame is None:
        print("[FAIL] 采帧失败：请确认 vision_behavior 已停止，且 USB 摄像头可用")
        return None
    path = _next_ref_path(out_dir, note=note)
    cv2.imwrite(str(path), frame)
    ms = getattr(cap, "last_capture_ms", 0.0)
    line = f"[OK] {path.name}  cap={ms:.0f}ms  库内共 {len(_list_refs(out_dir))} 张"
    if matcher and matcher.enabled:
        r = matcher.match(frame)
        line += f"  自比最佳={r.similarity:.3f}({r.best_name})"
    print(line)
    return path


def run_interactive(cap, out_dir: Path, matcher: ObstacleRefMatcher | None) -> int:
    refs = _list_refs(out_dir)
    print("=== 纸盒参考图采集（多角度）===")
    print(f"保存目录: {out_dir}")
    print(f"已有 {len(refs)} 张；相似度匹配会与此目录内每一张逐一比对取最高 sim")
    print()
    print("操作说明:")
    print("  · 小车停在纸盒触发位，每次换角度/距离后按 Enter 拍一张")
    print("  · 输入 q 回车结束")
    print("  · 可选备注: 输入 note:left_30 再回车（下次拍照文件名带 left_30）")
    print()
    print("注意: 请先 Ctrl+C 停掉 run / run-obstacle，避免摄像头被占用")
    print()

    pending_note = ""
    while True:
        try:
            cmd = input(">>> Enter=拍照 | q=结束 | note:备注> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if cmd.lower() in ("q", "quit", "exit"):
            break
        if cmd.lower().startswith("note:"):
            pending_note = cmd.split(":", 1)[1].strip().replace(" ", "_")
            print(f"  下次文件名备注: {pending_note}")
            continue
        capture_one(cap, out_dir, note=pending_note, matcher=matcher)
        pending_note = ""

    print(f"\n完成。参考库 {out_dir} 共 {len(_list_refs(out_dir))} 张")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="纸盒多角度参考图采集")
    p.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_DIR,
        help=f"参考图目录（默认 {DEFAULT_DIR.relative_to(CAMERA_ROOT)}）",
    )
    p.add_argument("--once", action="store_true", help="只拍一张后退出")
    p.add_argument("--note", default="", help="文件名备注，如 front / left_30deg")
    p.add_argument(
        "--init-from-old",
        action="store_true",
        help="把 output/obstacle_calib_frames 复制到新库（仅缺失时）",
    )
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--no-preview-match", action="store_true", help="拍照后不跑参考图自比")
    args = p.parse_args()

    out_dir = args.out_dir.resolve()
    init_only = False
    if args.init_from_old:
        print(f">>> 从旧标定目录导入 → {out_dir}")
        n = init_from_old(out_dir)
        print(f"[OK] 新导入 {n} 张")
        init_only = not args.once

    matcher: ObstacleRefMatcher | None = None
    if not args.no_preview_match:
        cfg = load_obstacle_config(CAMERA_ROOT / "config" / "yolo_obstacle.yaml")
        matcher = ObstacleRefMatcher(cfg, camera_root=CAMERA_ROOT)
        matcher._dir = out_dir
        matcher._refs.clear()
        matcher._load_refs()

    if init_only:
        print(f"参考库 {out_dir} 共 {len(_list_refs(out_dir))} 张")
        return 0

    cap = open_fast_capture(width=args.width, height=args.height, pipeline=False)
    try:
        cap.warmup(2)
        if args.once:
            ok = capture_one(cap, out_dir, note=args.note, matcher=matcher)
            return 0 if ok else 1
        return run_interactive(cap, out_dir, matcher)
    finally:
        cap.close()


if __name__ == "__main__":
    raise SystemExit(main())
