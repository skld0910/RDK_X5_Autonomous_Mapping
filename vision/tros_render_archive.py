"""后台 TROS 原厂 YOLO 框图归档 — 与 detect-tros / render_feedback_0_0.jpeg 同源。"""

from __future__ import annotations

import queue
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from trash_bottle_yolo import run_tros_yolo_on_image
from yolo_test_frame_sink import DEFAULT_DIR, archive_tros_render


@dataclass
class _RenderJob:
    seq: int
    phase: str
    tag: str
    latency_ms: float
    image_path: Path
    output_dir: Path
    delete_image: bool = True


class TrosRenderArchive:
    """异步调用 TROS dnn_node_example_feedback，保存原厂 render_feedback 框图。"""

    def __init__(
        self,
        output_dir: Path | None = None,
        *,
        max_pending: int = 4,
        tros_timeout_sec: int = 90,
        logger=None,
        before_tros=None,
        after_tros=None,
    ) -> None:
        self.output_dir = (output_dir or DEFAULT_DIR).resolve()
        self.max_pending = max(1, int(max_pending))
        self.tros_timeout_sec = int(tros_timeout_sec)
        self._logger = logger
        self._before_tros = before_tros
        self._after_tros = after_tros
        self._queue: queue.Queue[_RenderJob | None] = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._worker, name="tros-render-archive", daemon=True)
        self._pending = 0
        self._lock = threading.Lock()
        self._saved = 0
        self._dropped = 0
        self._thread.start()

    def _log(self, level: str, msg: str) -> None:
        if self._logger is None:
            return
        getattr(self._logger, level)(msg)

    @property
    def pending(self) -> int:
        with self._lock:
            return self._pending

    def submit_bgr(
        self,
        bgr: np.ndarray,
        *,
        seq: int,
        phase: str,
        tag: str,
        latency_ms: float = 0.0,
    ) -> bool:
        if self._stop.is_set():
            return False
        with self._lock:
            if self._pending >= self.max_pending:
                self._dropped += 1
                self._log(
                    "warn",
                    f"YOLO原厂框图队列已满({self.max_pending})，丢弃 #{seq} "
                    f"(累计丢弃{self._dropped})",
                )
                return False
            self._pending += 1
        tmp = Path(tempfile.gettempdir()) / f"yolo_tros_src_{seq:05d}_{int(time.time()*1000)}.jpg"
        if not cv2.imwrite(str(tmp), bgr):
            with self._lock:
                self._pending -= 1
            self._log("warn", f"YOLO原厂框图 #{seq} 写临时图失败")
            return False
        self._queue.put(
            _RenderJob(
                seq=seq,
                phase=phase,
                tag=tag,
                latency_ms=latency_ms,
                image_path=tmp,
                output_dir=self.output_dir,
                delete_image=True,
            )
        )
        return True

    def stop(self, *, drain_timeout_sec: float = 0.0) -> None:
        self._stop.set()
        self._queue.put(None)
        if drain_timeout_sec > 0 and self._thread.is_alive():
            self._thread.join(timeout=drain_timeout_sec)

    def _worker(self) -> None:
        while True:
            job = self._queue.get()
            if job is None:
                break
            try:
                self._process(job)
            finally:
                with self._lock:
                    self._pending = max(0, self._pending - 1)

    def _process(self, job: _RenderJob) -> None:
        work = Path(tempfile.mkdtemp(prefix=f"tros_arch_{job.seq:05d}_"))
        paused = False
        try:
            if self._before_tros is not None:
                paused = bool(self._before_tros())
            t0 = time.monotonic()
            run_tros_yolo_on_image(
                job.image_path,
                work_dir=work,
                timeout_sec=self.tros_timeout_sec,
                verbose=False,
            )
            render_src = work / "render_feedback_0_0.jpeg"
            if not render_src.is_file():
                self._log(
                    "warn",
                    f"YOLO原厂框图 #{job.seq} 未生成 render_feedback（TROS 无输出）",
                )
                return
            dst = archive_tros_render(
                render_src,
                output_dir=job.output_dir,
                seq=job.seq,
                phase=job.phase,
                tag=job.tag,
                latency_ms=job.latency_ms,
            )
            elapsed = time.monotonic() - t0
            with self._lock:
                self._saved += 1
                saved = self._saved
            self._log(
                "info",
                f"YOLO原厂框图 #{job.seq} → {dst.name} "
                f"(TROS {elapsed:.1f}s, 已完成{saved})",
            )
        except Exception as exc:
            self._log("warn", f"YOLO原厂框图 #{job.seq} TROS 渲染失败: {exc}")
        finally:
            if paused and self._after_tros is not None:
                try:
                    self._after_tros()
                except Exception as exc:
                    self._log("warn", f"YOLO daemon 恢复失败: {exc}")
            shutil.rmtree(work, ignore_errors=True)
            if job.delete_image:
                job.image_path.unlink(missing_ok=True)
