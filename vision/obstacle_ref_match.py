"""纸盒触发位 — 参考图相似度（YOLO 未命中时的兜底屏障，sim≥min_similarity 触发）。"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np

CAMERA_ROOT = Path(__file__).resolve().parent


@dataclass
class RefMatchResult:
    similarity: float
    best_name: str
    triggered: bool
    latency_ms: float = 0.0
    best_zoom: float = 1.0

    @property
    def ok(self) -> bool:
        return self.triggered


def _prep_gray(bgr: np.ndarray, size: tuple[int, int]) -> np.ndarray:
    img = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _center_zoom(bgr: np.ndarray, zoom: float) -> np.ndarray:
    """中心放大，模拟从远到近靠近标定触发位。"""
    if zoom <= 1.0 + 1e-6:
        return bgr
    h, w = bgr.shape[:2]
    nh, nw = max(1, int(h / zoom)), max(1, int(w / zoom))
    y0, x0 = (h - nh) // 2, (w - nw) // 2
    crop = bgr[y0 : y0 + nh, x0 : x0 + nw]
    return cv2.resize(crop, (w, h), interpolation=cv2.INTER_LINEAR)


def _gray_cosine(a: np.ndarray, b: np.ndarray) -> float:
    fa = a.astype(np.float32).ravel()
    fb = b.astype(np.float32).ravel()
    fa = (fa - fa.mean()) / (fa.std() + 1e-6)
    fb = (fb - fb.mean()) / (fb.std() + 1e-6)
    return float(np.dot(fa, fb) / len(fa))


def frame_similarity(gray_a: np.ndarray, gray_b: np.ndarray) -> float:
    """灰度整幅相似度 [0,1]。"""
    ha = cv2.calcHist([gray_a], [0], None, [64], [0, 256])
    hb = cv2.calcHist([gray_b], [0], None, [64], [0, 256])
    cv2.normalize(ha, ha)
    cv2.normalize(hb, hb)
    hist_corr = float(cv2.compareHist(ha, hb, cv2.HISTCMP_CORREL))
    cos = _gray_cosine(gray_a, gray_b)
    return 0.45 * hist_corr + 0.55 * cos


def edge_similarity(gray_a: np.ndarray, gray_b: np.ndarray) -> float:
    """边缘结构相似度，对轻微失焦比直方图更稳。"""
    ea = cv2.Canny(gray_a, 40, 120)
    eb = cv2.Canny(gray_b, 40, 120)
    return _gray_cosine(ea, eb)


def combined_similarity(gray_a: np.ndarray, gray_b: np.ndarray) -> float:
    full = frame_similarity(gray_a, gray_b)
    edge = edge_similarity(gray_a, gray_b)
    return max(full, 0.35 * full + 0.65 * edge)


class ObstacleRefMatcher:
    """加载 obstacle_ref_library，巡航帧与库内每张参考图逐一比对取最高相似度。"""

    def __init__(self, cfg: dict[str, Any], *, camera_root: Path | None = None) -> None:
        self.cfg = cfg.get("ref_match") or {}
        self.enabled = bool(self.cfg.get("enabled", False))
        self.min_similarity = float(self.cfg.get("min_similarity", 0.85))
        self.min_similarity_close = float(
            self.cfg.get("min_similarity_close", self.min_similarity)
        )
        w, h = self.cfg.get("size", [160, 120])
        self._size = (int(w), int(h))
        self._center_zooms = [
            float(z) for z in (self.cfg.get("center_zooms") or [1.0, 1.3, 1.6, 2.0])
        ]
        self._ref_min_index = int(self.cfg.get("ref_min_index", 0) or 0)
        root = camera_root or CAMERA_ROOT
        rel = str(self.cfg.get("frames_dir", "output/obstacle_ref_library"))
        self._dir = (root / rel).resolve()
        self._refs: list[tuple[str, np.ndarray]] = []
        if self.enabled:
            self._load_refs()

    def _load_refs(self) -> None:
        if not self._dir.is_dir():
            return
        import re

        paths = sorted(self._dir.glob("*.jpg")) + sorted(self._dir.glob("*.jpeg"))
        for p in paths:
            if self._ref_min_index > 0:
                m = re.search(r"ref_(\d+)", p.stem, re.I)
                if not m or int(m.group(1)) < self._ref_min_index:
                    continue
            bgr = cv2.imread(str(p))
            if bgr is None or bgr.size == 0:
                continue
            gray = _prep_gray(bgr, self._size)
            self._refs.append((p.name, gray))
        if not self._refs:
            self.enabled = False

    @property
    def ref_count(self) -> int:
        return len(self._refs)

    def match(self, bgr: np.ndarray) -> RefMatchResult:
        if not self.enabled or not self._refs:
            return RefMatchResult(0.0, "", False, 0.0)

        t0 = time.monotonic()
        best_name = ""
        best_sim = -1.0
        best_zoom = 1.0
        for zoom in self._center_zooms:
            view = _center_zoom(bgr, zoom)
            gray = _prep_gray(view, self._size)
            for name, ref_gray in self._refs:
                s = combined_similarity(gray, ref_gray)
                if s > best_sim:
                    best_sim = s
                    best_name = name
                    best_zoom = zoom
        ms = (time.monotonic() - t0) * 1000.0
        triggered = best_sim >= self.min_similarity
        return RefMatchResult(best_sim, best_name, triggered, ms, best_zoom)


class AsyncRefMatcher:
    """后台线程持续比对参考图，视觉环只取最新结果，避免阻塞 YOLO 环。"""

    def __init__(self, matcher: ObstacleRefMatcher) -> None:
        self._matcher = matcher
        self.enabled = matcher.enabled
        self.min_similarity = matcher.min_similarity
        self.min_similarity_close = matcher.min_similarity_close
        self._lock = threading.Lock()
        self._latest = RefMatchResult(0.0, "", False, 0.0)
        self._pending: np.ndarray | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        if self.enabled:
            self._thread = threading.Thread(
                target=self._worker, name="ref-match-async", daemon=True
            )
            self._thread.start()

    @property
    def ref_count(self) -> int:
        return self._matcher.ref_count

    @property
    def last(self) -> RefMatchResult:
        with self._lock:
            return self._latest

    @property
    def last_latency_ms(self) -> float:
        return self.last.latency_ms

    def submit(self, bgr: np.ndarray) -> None:
        if not self.enabled:
            return
        with self._lock:
            self._pending = bgr.copy()

    def match(self, bgr: np.ndarray) -> RefMatchResult:
        """同步比对（复检等须当场结果的场景）。"""
        if not self.enabled:
            return RefMatchResult(0.0, "", False, 0.0)
        return self._matcher.match(bgr)

    def close(self) -> None:
        self._stop.set()

    def _worker(self) -> None:
        while not self._stop.is_set():
            frame: np.ndarray | None = None
            with self._lock:
                if self._pending is not None:
                    frame = self._pending
                    self._pending = None
            if frame is None:
                time.sleep(0.001)
                continue
            result = self._matcher.match(frame)
            with self._lock:
                self._latest = result


def load_ref_matcher(
    obstacle_cfg: dict[str, Any], *, camera_root: Path | None = None
) -> ObstacleRefMatcher:
    return ObstacleRefMatcher(obstacle_cfg, camera_root=camera_root)
