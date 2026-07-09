"""YOLO 检测框绘制 — 供实车测试存档与 detect-boxed 共用。"""

from __future__ import annotations

from vision_detect import effective_obstacle_thresh


def _mapped_obstacle_classes(obstacle_cfg: dict) -> frozenset[str]:
    return frozenset((obstacle_cfg.get("obstacle_classes") or {}).keys())


def color_for_detection(
    cls: str, score: float, obstacle_cfg: dict, margin: float
) -> tuple[int, int, int]:
    mapped = _mapped_obstacle_classes(obstacle_cfg)
    if cls == "bottle":
        return (255, 120, 0)
    if cls in mapped:
        thresh = effective_obstacle_thresh(cls, obstacle_cfg, margin)
        if score >= thresh:
            return (0, 220, 0)
        return (0, 200, 255)
    return (180, 180, 180)


def label_for_detection(
    cls: str, score: float, obstacle_cfg: dict, margin: float
) -> str:
    mapped = _mapped_obstacle_classes(obstacle_cfg)
    if cls in mapped:
        thresh = effective_obstacle_thresh(cls, obstacle_cfg, margin)
        tag = "纸盒OK" if score >= thresh else f"纸盒<{thresh:.2f}"
        return f"{tag} {cls} {score:.3f}"
    if cls == "bottle":
        return f"bottle {score:.3f}"
    return f"{cls} {score:.3f}"


def draw_yolo_detections(
    bgr: np.ndarray,
    detections: list[tuple[str, float, tuple[int, int, int, int]]],
    *,
    obstacle_cfg: dict,
    margin: float,
    header: str = "",
) -> np.ndarray:
    import cv2

    out = bgr.copy()
    h, w = out.shape[:2]
    for cls, score, (x1, y1, x2, y2) in sorted(detections, key=lambda d: d[1]):
        x1 = max(0, min(w - 1, x1))
        y1 = max(0, min(h - 1, y1))
        x2 = max(0, min(w, x2))
        y2 = max(0, min(h, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        color = color_for_detection(cls, score, obstacle_cfg, margin)
        mapped = _mapped_obstacle_classes(obstacle_cfg)
        thick = 3 if cls in mapped or cls == "bottle" else 2
        cv2.rectangle(out, (x1, y1), (x2, y2), color, thick)
        label = label_for_detection(cls, score, obstacle_cfg, margin)
        (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        ty = max(th + 6, y1)
        cv2.rectangle(out, (x1, ty - th - 8), (x1 + tw + 4, ty + baseline), color, -1)
        cv2.putText(out, label, (x1 + 2, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
    if header:
        cv2.rectangle(out, (4, 4), (min(w - 4, 720), 32), (0, 0, 0), -1)
        cv2.putText(out, header, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    legend = "Green=纸盒触发  Yellow=映射类未达标  Orange=bottle  Gray=其他"
    cv2.rectangle(out, (4, h - 28), (min(w - 4, 620), h - 4), (0, 0, 0), -1)
    cv2.putText(out, legend, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return out
