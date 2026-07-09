#!/usr/bin/env python3
"""读取标定配置，采一帧并输出 S_blur / 标定后 U / 是否应触发停车。"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np
import yaml

CODE_DIR = Path(__file__).resolve().parents[1] / "embodied_competition" / "code"
sys.path.insert(0, str(CODE_DIR))
from uncertainty_core import normalize_blur  # noqa: E402

DEFAULT_CALIB = Path(__file__).resolve().parents[1] / "config" / "blur_calib.yaml"


def capture_mjpg(device: str, width: int, height: int, out: Path, timeout: int = 12) -> bool:
    cmd = [
        "timeout", str(timeout),
        "v4l2-ctl", "-d", device,
        f"--set-fmt-video=width={width},height={height},pixelformat=MJPG",
        "--stream-mmap", "--stream-count=1", f"--stream-to={out}",
    ]
    try:
        subprocess.run(cmd, check=True, capture_output=True)
    except subprocess.CalledProcessError:
        return False
    return out.is_file() and out.stat().st_size > 0


def compute_u_blur_only(s_blur: float, low: float, high: float) -> float:
    b = normalize_blur(s_blur, low=low, high=high)
    return float(np.clip(1.0 - b, 0.0, 1.0))


def main() -> int:
    parser = argparse.ArgumentParser(description="标定版 blur 检测（单帧）")
    parser.add_argument("--calib", type=Path, default=DEFAULT_CALIB)
    parser.add_argument("--image", type=Path, default=None, help="已有图片则跳过采集")
    parser.add_argument("--label", type=str, default="", help="备注，如 far_60cm / near_30cm")
    args = parser.parse_args()

    cfg = yaml.safe_load(args.calib.read_text(encoding="utf-8"))
    cam = cfg["camera"]
    bn = cfg["blur_normalize"]
    tr = cfg["trigger"]
    unc = cfg["uncertainty"]

    if args.image:
        frame = cv2.imread(str(args.image))
        if frame is None:
            print(f"[FAIL] 无法读取 {args.image}", file=sys.stderr)
            return 1
    else:
        with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as tf:
            tmp = Path(tf.name)
        if not capture_mjpg(cam["device"], cam["width"], cam["height"], tmp):
            print("[FAIL] 采集失败", file=sys.stderr)
            return 1
        frame = cv2.imread(str(tmp))
        tmp.unlink(missing_ok=True)

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    s_blur = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    u = compute_u_blur_only(s_blur, bn["low"], bn["high"])
    should_stop = s_blur < tr["s_blur_stop"] or u >= unc["u_threshold_stop"]

    label = f" [{args.label}]" if args.label else ""
    print(f"=== 标定 blur 检测{label} ===")
    print(f"分辨率:     {frame.shape[1]}x{frame.shape[0]}")
    print(f"S_blur:     {s_blur:.1f}")
    print(f"U (blur):   {u:.3f}   (阈值 U_stop={unc['u_threshold_stop']})")
    print(f"S_blur_stop: {tr['s_blur_stop']}  →  {'触发停车' if should_stop else '继续行驶'}")

    if cfg.get("measurements"):
        print("\n参考标定点:")
        for name, m in cfg["measurements"].items():
            print(f"  {name}: {m['distance_m']}m  S_blur={m['s_blur']}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
