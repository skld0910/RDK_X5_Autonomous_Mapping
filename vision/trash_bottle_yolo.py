"""TROS YOLOv8 bottle 检测 — 常驻 BPU daemon（快）+ 冷启动 fallback（慢）。"""

from __future__ import annotations

import re
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from obstacle_yolo import bbox_features

CAMERA_ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG = CAMERA_ROOT / "config" / "yolo_trash_bottle.yaml"

DET_LINE_RE = re.compile(
    r"det rect:\s*([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+),\s*"
    r"det type:\s*(\w+),\s*score:\s*([\d.]+)"
)

_daemon: Any = None


def set_daemon(daemon: Any) -> None:
    global _daemon
    _daemon = daemon


def get_daemon() -> Any:
    return _daemon


@dataclass
class BottleDetection:
    bottle_score: float
    bbox: tuple[int, int, int, int] | None
    all_detections: list[tuple[str, float, tuple[int, int, int, int]]]
    raw_log: str
    latency_ms: float = 0.0
    backend: str = "cold"
    matched_class: str = "bottle"  # 实际命中的 COCO 类（含备用映射）
    inference_ok: bool = True
    timed_out: bool = False

    @property
    def has_bottle(self) -> bool:
        return self.bottle_score > 0.0

    @property
    def bbox_height(self) -> int:
        if self.bbox is None:
            return 0
        return max(0, self.bbox[3] - self.bbox[1])

    def bbox_h_ratio(self, frame_height: int = 480) -> float:
        if frame_height <= 0:
            return 0.0
        return self.bbox_height / float(frame_height)


def load_trash_bottle_config(path: Path | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_CONFIG
    with open(cfg_path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def mapped_bottle_classes(cfg: dict[str, Any] | None = None) -> list[str]:
    cfg = cfg or load_trash_bottle_config()
    primary = str(cfg.get("primary_class") or cfg.get("target_class") or "bottle")
    backups = [str(b) for b in (cfg.get("backup_classes") or [])]
    order: list[str] = []
    if primary:
        order.append(primary)
    for b in backups:
        if b and b not in order:
            order.append(b)
    return order


def effective_bottle_thresh(
    cfg: dict[str, Any], *, recheck: bool = False, score_margin: float = 0.0
) -> float:
    conf = cfg["confidence"]
    base = float(conf["recheck_min_score"] if recheck else conf["min_score"])
    return max(0.05, base - float(score_margin))


def pick_best_bottle_from_dets(
    dets: list[tuple[str, float, tuple[int, int, int, int]]],
    cfg: dict[str, Any] | None = None,
) -> tuple[str, float, tuple[int, int, int, int] | None]:
    if not dets:
        return "bottle", 0.0, None
    cfg = cfg or load_trash_bottle_config()
    for cls in mapped_bottle_classes(cfg):
        hits = [(s, bb) for c, s, bb in dets if c == cls]
        if hits:
            score, bbox = max(hits, key=lambda x: x[0])
            return cls, float(score), bbox
    return "bottle", 0.0, None


def bottle_detection_from_dets(
    dets: list[tuple[str, float, tuple[int, int, int, int]]],
    cfg: dict[str, Any] | None = None,
    *,
    raw_log: str = "",
    latency_ms: float = 0.0,
    backend: str = "daemon",
    inference_ok: bool = True,
    timed_out: bool = False,
) -> BottleDetection:
    cls, score, bbox = pick_best_bottle_from_dets(dets, cfg)
    return BottleDetection(
        bottle_score=score,
        bbox=bbox,
        all_detections=dets,
        raw_log=raw_log,
        latency_ms=latency_ms,
        backend=backend,
        matched_class=cls,
        inference_ok=inference_ok,
        timed_out=timed_out,
    )


def parse_bottle_from_log(text: str, cfg: dict[str, Any] | None = None) -> BottleDetection:
    dets: list[tuple[str, float, tuple[int, int, int, int]]] = []
    for m in DET_LINE_RE.finditer(text):
        x1, y1, x2, y2 = (int(float(v)) for v in m.groups()[:4])
        cls_name = m.group(5)
        score = float(m.group(6))
        dets.append((cls_name, score, (x1, y1, x2, y2)))

    out = bottle_detection_from_dets(dets, cfg, raw_log=text, backend="cold")
    out.latency_ms = 0.0
    return out


def run_tros_yolo_on_image(
    image_path: Path,
    work_dir: Path | None = None,
    timeout_sec: int = 90,
    verbose: bool = False,
) -> BottleDetection:
    """冷启动 fallback — 每次 ~15-20s。"""
    image_path = Path(image_path).resolve()
    if not image_path.is_file():
        raise FileNotFoundError(f"图片不存在: {image_path}")

    work = work_dir or Path(tempfile.gettempdir()) / "trash_bottle_yolo"
    work.mkdir(parents=True, exist_ok=True)

    t0 = time.monotonic()
    setup = "set +u; source /opt/tros/humble/setup.bash"
    launch = (
        "ros2 launch dnn_node_example dnn_node_example_feedback.launch.py "
        f"dnn_example_image:={image_path} "
        "dnn_example_config_file:=config/yolov8workconfig.json"
    )
    cmd = f"{setup} && cd {work} && timeout {timeout_sec} {launch}"

    proc = subprocess.Popen(
        ["bash", "-lc", cmd],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    lines: list[str] = []
    deadline = time.time() + timeout_sec + 5

    assert proc.stdout is not None
    while time.time() < deadline:
        line = proc.stdout.readline()
        if not line:
            if proc.poll() is not None:
                break
            time.sleep(0.05)
            continue
        line = line.rstrip()
        lines.append(line)
        if verbose:
            print(f"    {line}")
        if "Draw result to file" in line or "render_feedback" in line:
            time.sleep(0.6)  # 等待 render_feedback 写盘完成
            break

    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=3)

    out = parse_bottle_from_log("\n".join(lines))
    out.latency_ms = (time.monotonic() - t0) * 1000.0
    return out


def _from_daemon_result(res: Any, cfg: dict[str, Any] | None = None) -> BottleDetection:
    dets = list(res.all_detections or [])
    if not dets and res.all_types:
        dets = [(cls, sc, (0, 0, 0, 0)) for cls, sc in res.all_types]
    return bottle_detection_from_dets(
        dets,
        cfg,
        raw_log="daemon",
        latency_ms=res.latency_ms,
        backend="daemon",
        inference_ok=bool(getattr(res, "inference_ok", True)),
        timed_out=bool(getattr(res, "timed_out", False)),
    )


def bottle_zone_summary(cfg: dict[str, Any]) -> str:
    """矩形触发区摘要，供实车启动日志使用。"""
    pos = cfg.get("position") or {}
    if not pos.get("zone_rect_enabled"):
        return "legacy"
    return (
        f"ox=[{pos.get('min_offset_x')},{pos.get('max_offset_x')}] "
        f"area=[{pos.get('min_area_ratio')},{pos.get('max_area_ratio')}] "
        f"h=[{pos.get('min_h_ratio')},{pos.get('max_h_ratio')}]"
    )


def detect_bottle_from_frame(
    frame: np.ndarray,
    work_dir: Path | None = None,
    verbose: bool = False,
    infer_timeout_sec: float = 0.35,
) -> BottleDetection:
    daemon = get_daemon()
    if daemon is not None and daemon.alive:
        return _from_daemon_result(
            daemon.detect_bgr(frame, timeout_sec=infer_timeout_sec)
        )

    tmp = Path(tempfile.gettempdir()) / f"trash_bottle_frame_{int(time.time() * 1000)}.jpg"
    if not cv2.imwrite(str(tmp), frame):
        raise RuntimeError("无法写入临时图片")
    try:
        return run_tros_yolo_on_image(tmp, work_dir=work_dir, verbose=verbose)
    finally:
        tmp.unlink(missing_ok=True)


def detect_bottle_from_file(path: Path, verbose: bool = False) -> BottleDetection:
    daemon = get_daemon()
    if daemon is not None and daemon.alive:
        return _from_daemon_result(daemon.detect_file(path))

    return run_tros_yolo_on_image(path, verbose=verbose)


def bottle_passes_threshold(
    score: float,
    cfg: dict[str, Any],
    *,
    recheck: bool = False,
) -> bool:
    conf = cfg["confidence"]
    thresh = conf["recheck_min_score"] if recheck else conf["min_score"]
    return score >= float(thresh)


def _zone_rect_enabled(cfg: dict[str, Any]) -> bool:
    return bool((cfg.get("position") or {}).get("zone_rect_enabled"))


def bottle_zone_failures(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> list[str]:
    """返回未通过的矩形区检查项（空列表=在框内）。"""
    if det.bbox is None:
        return ["无框"]
    pos = cfg.get("position") or {}
    if not pos:
        return []
    feat = bbox_features(det.bbox, frame_width=frame_width, frame_height=frame_height)
    fails: list[str] = []

    if pos.get("zone_rect_enabled"):
        bounds = [
            ("offset_x", "min_offset_x", feat["offset_x"], lambda v, b: v >= b, "左界"),
            ("offset_x", "max_offset_x", feat["offset_x"], lambda v, b: v <= b, "右界"),
            ("area_ratio", "min_area_ratio", feat["area_ratio"], lambda v, b: v >= b, "远界"),
            ("area_ratio", "max_area_ratio", feat["area_ratio"], lambda v, b: v <= b, "近界"),
            ("h_ratio", "min_h_ratio", feat["h_ratio"], lambda v, b: v >= b, "远界h"),
            ("h_ratio", "max_h_ratio", feat["h_ratio"], lambda v, b: v <= b, "近界h"),
        ]
        for _key, cfg_key, val, ok_fn, label in bounds:
            bound = pos.get(cfg_key)
            if bound is None:
                continue
            b = float(bound)
            if not ok_fn(val, b):
                fails.append(f"{label} {cfg_key}={b:.3f} 当前={val:.3f}")
        return fails

    max_ox = pos.get("max_offset_x")
    if max_ox is not None and abs(feat["offset_x"]) > float(max_ox):
        fails.append(f"offset={feat['offset_x']:+.2f}>±{max_ox}")
    min_h = pos.get("min_h_ratio")
    if min_h is not None and feat["h_ratio"] < float(min_h):
        fails.append(f"h={feat['h_ratio']:.2f}<{min_h}")
    min_area = pos.get("min_area_ratio")
    if min_area is not None and feat["area_ratio"] < float(min_area):
        fails.append(f"area={feat['area_ratio']:.2f}<{min_area}")
    return fails


def bottle_passes_proximity(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> bool:
    """框在触发区内（矩形四向界或 legacy 仅下限）。"""
    pos = cfg.get("position") or {}
    if not pos or det.bbox is None:
        confirm = cfg.get("confirm", {})
        min_ratio = confirm.get("min_bbox_h_ratio")
        if min_ratio is None:
            return True
        return det.bbox_h_ratio(frame_height) >= float(min_ratio)
    if _zone_rect_enabled(cfg):
        return len(bottle_zone_failures(
            det, cfg, frame_width=frame_width, frame_height=frame_height
        )) == 0
    feat = bbox_features(det.bbox, frame_width=frame_width, frame_height=frame_height)
    min_h = pos.get("min_h_ratio")
    if min_h is not None and feat["h_ratio"] < float(min_h):
        return False
    min_area = pos.get("min_area_ratio")
    if min_area is not None and feat["area_ratio"] < float(min_area):
        return False
    max_area = pos.get("max_area_ratio")
    if max_area is not None and feat["area_ratio"] > float(max_area):
        return False
    max_h = pos.get("max_h_ratio")
    if max_h is not None and feat["h_ratio"] > float(max_h):
        return False
    return True


def bottle_passes_position(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> bool:
    """横向在触发区内；zone_rect 时由 bottle_passes_proximity 统一判定。"""
    if _zone_rect_enabled(cfg):
        return True
    pos = cfg.get("position") or {}
    if not pos or det.bbox is None:
        return True
    feat = bbox_features(det.bbox, frame_width=frame_width, frame_height=frame_height)
    min_ox = pos.get("min_offset_x")
    if min_ox is not None and feat["offset_x"] < float(min_ox):
        return False
    max_ox = pos.get("max_offset_x")
    if max_ox is not None and feat["offset_x"] > float(max_ox):
        return False
    if max_ox is not None and min_ox is None and abs(feat["offset_x"]) > float(max_ox):
        return False
    return True


def bottle_position_reason(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> str:
    if det.bbox is None:
        return "无框"
    pos = cfg.get("position") or {}
    if not pos:
        return "位置未限制"
    feat = bbox_features(det.bbox, frame_width=frame_width, frame_height=frame_height)
    fails = bottle_zone_failures(
        det, cfg, frame_width=frame_width, frame_height=frame_height
    )
    if fails:
        return "框外: " + "; ".join(fails)
    if pos.get("zone_rect_enabled"):
        return (
            f"框内 ox={feat['offset_x']:+.2f} area={feat['area_ratio']:.3f} "
            f"h={feat['h_ratio']:.3f}"
        )
    parts: list[str] = []
    max_ox = pos.get("max_offset_x")
    if max_ox is not None:
        ok = abs(feat["offset_x"]) <= float(max_ox)
        parts.append(f"offset={feat['offset_x']:+.2f}{'OK' if ok else f'>±{max_ox}'}")
    min_h = pos.get("min_h_ratio")
    if min_h is not None:
        ok = feat["h_ratio"] >= float(min_h)
        parts.append(f"h={feat['h_ratio']:.2f}{'OK' if ok else f'<{min_h}'}")
    min_area = pos.get("min_area_ratio")
    if min_area is not None:
        ok = feat["area_ratio"] >= float(min_area)
        parts.append(f"area={feat['area_ratio']:.2f}{'OK' if ok else f'<{min_area}'}")
    return " ".join(parts) if parts else f"居中 offset={feat['offset_x']:+.2f}"


def bottle_triggers(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    recheck: bool = False,
    frame_width: int = 640,
    frame_height: int = 480,
    score_margin: float = 0.0,
) -> bool:
    """score + 可选 h_ratio/居中（仅巡航首次触发，复检不卡位置/尺寸）。"""
    if det.bottle_score <= 0.0 or det.bbox is None:
        return False
    thresh = effective_bottle_thresh(cfg, recheck=recheck, score_margin=score_margin)
    if det.bottle_score < thresh:
        return False
    if recheck:
        return True
    if not bottle_passes_proximity(
        det, cfg, frame_width=frame_width, frame_height=frame_height
    ):
        return False
    if not bottle_passes_position(
        det, cfg, frame_width=frame_width, frame_height=frame_height
    ):
        return False
    return True


def bottle_trigger_reason(
    det: BottleDetection,
    cfg: dict[str, Any],
    *,
    recheck: bool = False,
    frame_width: int = 640,
    frame_height: int = 480,
    score_margin: float = 0.0,
) -> str:
    if det.bbox is None or det.bottle_score <= 0.0:
        return "无检测框(BPU未输出bottle/cup/wine glass)"
    thresh = effective_bottle_thresh(cfg, recheck=recheck, score_margin=score_margin)
    cls = getattr(det, "matched_class", "bottle")
    if bottle_triggers(
        det,
        cfg,
        recheck=recheck,
        frame_width=frame_width,
        frame_height=frame_height,
        score_margin=score_margin,
    ):
        pos = bottle_position_reason(
            det, cfg, frame_width=frame_width, frame_height=frame_height
        )
        return f"{cls} score≥{thresh:.2f} {pos}"
    if not recheck and det.bbox is not None:
        if not bottle_passes_proximity(
            det, cfg, frame_width=frame_width, frame_height=frame_height
        ):
            pos = bottle_position_reason(
                det, cfg, frame_width=frame_width, frame_height=frame_height
            )
            return f"{cls} score={det.bottle_score:.3f} 距离未达标({pos})"
        if not bottle_passes_position(
            det, cfg, frame_width=frame_width, frame_height=frame_height
        ):
            pos = bottle_position_reason(
                det, cfg, frame_width=frame_width, frame_height=frame_height
            )
            return f"{cls} score={det.bottle_score:.3f} 位置未达标({pos})"
    return f"{cls} score={det.bottle_score:.3f}<{thresh:.2f}"
