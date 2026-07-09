"""测试用 YOLO 原厂检测框图 — 每次重新开始测试时清空目录，避免冗余。"""

from __future__ import annotations

import re
import shutil
from pathlib import Path

DEFAULT_DIR = Path(__file__).resolve().parent / "output" / "yolo_test_frames"


def clear_yolo_test_frames(output_dir: Path | None = None) -> Path:
    """删除目录内全部旧图并重建空目录。"""
    d = (output_dir or DEFAULT_DIR).resolve()
    if d.is_dir():
        shutil.rmtree(d)
    d.mkdir(parents=True, exist_ok=True)
    return d


def _safe_tag(text: str, max_len: int = 48) -> str:
    s = re.sub(r"[^\w\-+.]+", "_", str(text).strip())
    return (s[:max_len] or "frame").strip("_")


def archive_tros_render(
    render_src: Path,
    *,
    output_dir: Path | None = None,
    seq: int,
    phase: str = "detect",
    tag: str = "frame",
    latency_ms: float = 0.0,
) -> Path:
    """复制 TROS 原厂 render_feedback_0_0.jpeg 到测试目录。"""
    src = Path(render_src).resolve()
    if not src.is_file():
        raise FileNotFoundError(f"TROS 原厂框图不存在: {src}")
    d = (output_dir or DEFAULT_DIR).resolve()
    d.mkdir(parents=True, exist_ok=True)
    ext = src.suffix.lower() if src.suffix else ".jpeg"
    name = f"{seq:05d}_{_safe_tag(phase)}_{_safe_tag(tag)}_{int(latency_ms):03d}ms_tros{ext}"
    dst = d / name
    shutil.copy2(src, dst)
    return dst
