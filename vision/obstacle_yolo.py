"""纸盒 YOLO 映射与过滤 — COCO 类 → 用户意义上的「纸盒障碍」。

映射示例（见 config/yolo_obstacle.yaml）：
  refrigerator / suitcase / vase → 纸盒触发候选

过滤链：min_confidence → 矩形触发区（offset_x, h_ratio, area_ratio）→ confirm streak
参考图兜底：ref_match.yolo_primary=true 时，YOLO 无映射类则 ref  alone 不可触发。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

CAMERA_ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG = CAMERA_ROOT / "config" / "yolo_obstacle.yaml"


@dataclass
class ObstacleHit:
    coco_class: str
    display_name: str
    score: float
    bbox: tuple[int, int, int, int]  # x1, y1, x2, y2

    @property
    def is_obstacle(self) -> bool:
        return True


def load_obstacle_config(path: Path | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_CONFIG
    with open(cfg_path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def is_obstacle_class(coco_class: str, score: float, cfg: dict[str, Any] | None = None) -> bool:
    cfg = cfg or load_obstacle_config()
    rules = cfg.get("obstacle_classes") or {}
    rule = rules.get(coco_class)
    if rule is None:
        return False
    return float(score) >= float(rule.get("min_confidence", 0.25))


def mapped_class_names(cfg: dict[str, Any] | None = None) -> list[str]:
    cfg = cfg or load_obstacle_config()
    primary = str(cfg.get("primary_class", "") or "")
    backups = [str(b) for b in (cfg.get("backup_classes") or [])]
    order: list[str] = []
    if primary:
        order.append(primary)
    for b in backups:
        if b and b not in order:
            order.append(b)
    for name in (cfg.get("obstacle_classes") or {}):
        if name not in order:
            order.append(name)
    return order


def pick_best_obstacle_hit(
    hits: list[ObstacleHit], cfg: dict[str, Any] | None = None
) -> ObstacleHit | None:
    if not hits:
        return None
    cfg = cfg or load_obstacle_config()
    for cls in mapped_class_names(cfg):
        cls_hits = [h for h in hits if h.coco_class == cls]
        if cls_hits:
            return max(cls_hits, key=lambda h: h.score)
    return max(hits, key=lambda h: h.score)


def bbox_features(
    bbox: tuple[int, int, int, int], *, frame_width: int = 640, frame_height: int = 480
) -> dict[str, float]:
    x1, y1, x2, y2 = bbox
    h = max(0, y2 - y1)
    w = max(0, x2 - x1)
    cx = (x1 + x2) / 2.0
    fw = max(1, frame_width)
    fh = max(1, frame_height)
    return {
        "offset_x": (cx - fw / 2.0) / (fw / 2.0),
        "h_ratio": h / fh,
        "w_ratio": w / fw,
        "area_ratio": (w * h) / float(fw * fh),
    }


def obstacle_zone_summary(cfg: dict[str, Any]) -> str:
    """矩形触发区摘要，供实车启动日志使用。"""
    pos = cfg.get("position") or {}
    if not pos.get("zone_rect_enabled"):
        return "legacy"
    return (
        f"ox=[{pos.get('min_offset_x')},{pos.get('max_offset_x')}] "
        f"area=[{pos.get('min_area_ratio')},{pos.get('max_area_ratio')}] "
        f"h=[{pos.get('min_h_ratio')},{pos.get('max_h_ratio')}]"
    )


def _zone_rect_enabled(cfg: dict[str, Any]) -> bool:
    return bool((cfg.get("position") or {}).get("zone_rect_enabled"))


def obstacle_zone_failures(
    hit: ObstacleHit,
    cfg: dict[str, Any] | None = None,
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> list[str]:
    """返回未通过的矩形区检查项（空列表=在框内）。"""
    cfg = cfg or load_obstacle_config()
    pos = cfg.get("position") or {}
    if not pos:
        return []
    feat = bbox_features(hit.bbox, frame_width=frame_width, frame_height=frame_height)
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


def obstacle_passes_proximity(
    hit: ObstacleHit,
    cfg: dict[str, Any] | None = None,
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> bool:
    """框在触发区内（矩形四向界或 legacy 仅下限）。"""
    cfg = cfg or load_obstacle_config()
    pos = cfg.get("position") or {}
    if not pos:
        return True
    if _zone_rect_enabled(cfg):
        return (
            len(
                obstacle_zone_failures(
                    hit, cfg, frame_width=frame_width, frame_height=frame_height
                )
            )
            == 0
        )
    feat = bbox_features(hit.bbox, frame_width=frame_width, frame_height=frame_height)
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


def obstacle_passes_position(
    hit: ObstacleHit,
    cfg: dict[str, Any] | None = None,
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> bool:
    if _zone_rect_enabled(cfg or load_obstacle_config()):
        return obstacle_passes_proximity(
            hit, cfg, frame_width=frame_width, frame_height=frame_height
        )
    cfg = cfg or load_obstacle_config()
    pos = cfg.get("position") or {}
    if not pos:
        return True
    feat = bbox_features(hit.bbox, frame_width=frame_width, frame_height=frame_height)
    max_ox = pos.get("max_offset_x")
    if max_ox is not None and abs(feat["offset_x"]) > float(max_ox):
        return False
    min_h = pos.get("min_h_ratio")
    if min_h is not None and feat["h_ratio"] < float(min_h):
        return False
    min_area = pos.get("min_area_ratio")
    if min_area is not None and feat["area_ratio"] < float(min_area):
        return False
    return True


def obstacle_position_reason(
    hit: ObstacleHit | None,
    cfg: dict[str, Any] | None = None,
    *,
    frame_width: int = 640,
    frame_height: int = 480,
) -> str:
    if hit is None:
        return "无框"
    cfg = cfg or load_obstacle_config()
    pos = cfg.get("position") or {}
    if not pos:
        return "位置未限制"
    feat = bbox_features(hit.bbox, frame_width=frame_width, frame_height=frame_height)
    fails = obstacle_zone_failures(
        hit, cfg, frame_width=frame_width, frame_height=frame_height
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
    return " ".join(parts) if parts else "位置OK"


def display_name_for(coco_class: str, cfg: dict[str, Any] | None = None) -> str | None:
    cfg = cfg or load_obstacle_config()
    if coco_class not in (cfg.get("obstacle_classes") or {}):
        return None
    return str(cfg.get("display_name", "纸盒"))


def filter_obstacle_hits(
    class_names: list[str],
    scores: list[float] | None = None,
    bboxes: list[tuple[int, int, int, int]] | None = None,
    cfg: dict[str, Any] | None = None,
    *,
    score_margin: float = 0.0,
) -> list[ObstacleHit]:
    cfg = cfg or load_obstacle_config()
    label = str(cfg.get("display_name", "纸盒"))
    rules = cfg.get("obstacle_classes") or {}
    hits: list[ObstacleHit] = []
    for i, name in enumerate(class_names):
        if name not in rules:
            continue
        score = float(scores[i]) if scores else 1.0
        base = float(rules[name].get("min_confidence", 0.25))
        thresh = max(0.05, base - float(score_margin))
        if score < thresh:
            continue
        bbox = bboxes[i] if bboxes else (0, 0, 0, 0)
        hits.append(ObstacleHit(name, label, score, bbox))
    return hits


def has_obstacle(class_names: list[str], scores: list[float] | None = None, cfg: dict[str, Any] | None = None) -> bool:
    cfg = cfg or load_obstacle_config()
    for i, name in enumerate(class_names):
        score = float(scores[i]) if scores else 1.0
        if is_obstacle_class(name, score, cfg):
            return True
    return False


def draw_obstacle_box(
    bgr: np.ndarray,
    hit: ObstacleHit,
    color: tuple[int, int, int] = (0, 180, 0),
) -> np.ndarray:
    from PIL import Image, ImageDraw, ImageFont

    out = bgr.copy()
    x1, y1, x2, y2 = hit.bbox
    cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)

    text = f"{hit.display_name} {hit.score:.2f}"
    note = f"({hit.coco_class})"
    font_paths = [
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc",
    ]
    font = None
    for fp in font_paths:
        if Path(fp).is_file():
            font = ImageFont.truetype(fp, 22)
            break
    if font is None:
        font = ImageFont.load_default()

    rgb = cv2.cvtColor(out, cv2.COLOR_BGR2RGB)
    pil = Image.fromarray(rgb)
    draw = ImageDraw.Draw(pil)
    tb = draw.textbbox((0, 0), text, font=font)
    tw, th = tb[2] - tb[0], tb[3] - tb[1]
    ty = max(0, y1 - th - 8)
    draw.rectangle((x1, ty, x1 + tw + 6, ty + th + 6), fill=(color[2], color[1], color[0]))
    draw.text((x1 + 3, ty + 2), text, font=font, fill=(255, 255, 255))
    draw.text((x1, y2 + 4), note, font=font, fill=(color[2], color[1], color[0]))
    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


def relabel_from_calibration(
    cfg: dict[str, Any] | None = None,
    out_path: Path | None = None,
) -> Path:
    cfg = cfg or load_obstacle_config()
    cal = cfg["calibration"]
    src = Path(cal["source_image"])
    if not src.is_file():
        src = CAMERA_ROOT / cal["source_image"]
    if not src.is_file():
        raise FileNotFoundError(f"标定原图不存在: {src}")

    img = cv2.imread(str(src))
    if img is None:
        raise RuntimeError(f"无法读取: {src}")

    display = str(cfg.get("display_name", "纸盒"))
    for det in cal["detections"]:
        x1, y1, x2, y2 = [int(v) for v in det["bbox"]]
        hit = ObstacleHit(
            coco_class=str(det["coco_class"]),
            display_name=display,
            score=float(det["score"]),
            bbox=(x1, y1, x2, y2),
        )
        img = draw_obstacle_box(img, hit)

    if out_path is None:
        out_path = Path.home() / "data" / "results" / "d7" / "obstacle_box_labeled.jpg"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), img)
    return out_path
