#!/usr/bin/env python3
"""bottle 参考图库 — 多角度拍照，供后续 ref_match 相似度兜底（与纸盒库同流程）。"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import cv2

CAMERA_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAMERA_ROOT))

from capture_util import open_fast_capture  # noqa: E402
from obstacle_ref_match import ObstacleRefMatcher  # noqa: E402
from trash_bottle_yolo import load_trash_bottle_config  # noqa: E402

DEFAULT_DIR = CAMERA_ROOT / "output" / "bottle_ref_library"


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


def capture_one(
    cap,
    out_dir: Path,
    *,
    note: str = "",
    matcher: ObstacleRefMatcher | None = None,
) -> Path | None:
    frame = cap.read(timeout_sec=8)
    if frame is None:
        print("[FAIL] 采帧失败：请确认 vision 节点已停止，且 USB 摄像头可用")
        return None
    path = _next_ref_path(out_dir, note=note)
    cv2.imwrite(str(path), frame)
    ms = getattr(cap, "last_capture_ms", 0.0)
    line = f"[OK] {path.name}  cap={ms:.0f}ms  库内共 {len(_list_refs(out_dir))} 张"
    if matcher and matcher._refs:
        r = matcher.match(frame)
        line += f"  自比最佳={r.similarity:.3f}({r.best_name})"
    print(line)
    return path


def run_interactive(cap, out_dir: Path, matcher: ObstacleRefMatcher | None) -> int:
    refs = _list_refs(out_dir)
    print("=== bottle 参考图采集（多角度）===")
    print(f"保存目录: {out_dir}")
    print(f"已有 {len(refs)} 张")
    print()
    print("操作: Enter=拍照 | q=结束 | note:备注=下次文件名备注")
    print("注意: 请先停掉 run / run-bottle / run-obstacle")
    print()

    pending_note = ""
    while True:
        try:
            cmd = input(">>> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if cmd.lower() in ("q", "quit", "exit"):
            break
        if cmd.lower().startswith("note:"):
            pending_note = cmd.split(":", 1)[1].strip().replace(" ", "_")
            print(f"  下次备注: {pending_note}")
            continue
        capture_one(cap, out_dir, note=pending_note, matcher=matcher)
        pending_note = ""

    print(f"\n完成。参考库共 {len(_list_refs(out_dir))} 张")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="bottle 多角度参考图采集")
    p.add_argument("--out-dir", type=Path, default=DEFAULT_DIR)
    p.add_argument("--once", action="store_true", help="只拍一张")
    p.add_argument("--note", default="", help="文件名备注")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--no-preview-match", action="store_true")
    args = p.parse_args()

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    matcher: ObstacleRefMatcher | None = None
    if not args.no_preview_match:
        cfg = load_trash_bottle_config(CAMERA_ROOT / "config" / "yolo_trash_bottle.yaml")
        matcher = ObstacleRefMatcher(cfg, camera_root=CAMERA_ROOT)
        matcher._dir = out_dir
        matcher._refs.clear()
        matcher._load_refs()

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
