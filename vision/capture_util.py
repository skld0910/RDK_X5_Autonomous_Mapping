"""RDK Sonix 摄像头采集 — OpenCV 常驻（~60ms）优先，v4l2 单次 fallback。"""

from __future__ import annotations

import subprocess
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np


class V4L2MjpegCapture:
    """单次 v4l2-ctl 采帧；约 550ms/帧，仅作 fallback。"""

    def __init__(
        self,
        device: str = "/dev/video0",
        width: int = 640,
        height: int = 480,
        timeout_sec: int = 12,
    ) -> None:
        self.device = device
        self.width = width
        self.height = height
        self.timeout_sec = timeout_sec
        self._tmp = Path(tempfile.gettempdir()) / "blur_cap_frame.jpg"
        self._last_capture_ms: float = 0.0
        self._frame_count = 0
        self.backend = "v4l2"

    @property
    def last_capture_ms(self) -> float:
        return self._last_capture_ms

    @property
    def estimated_hz(self) -> float:
        if self._last_capture_ms <= 0:
            return 0.0
        return 1000.0 / self._last_capture_ms

    def warmup(self, n: int = 2) -> bool:
        ok = True
        for _ in range(n):
            if self.read() is None:
                ok = False
        return ok

    def read(self, timeout_sec: int | None = None) -> np.ndarray | None:
        for attempt in range(3):
            frame = self._read_once(timeout_sec=timeout_sec)
            if frame is not None:
                return frame
            if attempt < 2:
                time.sleep(0.05)
        return None

    def _read_once(self, timeout_sec: int | None = None) -> np.ndarray | None:
        t0 = time.monotonic()
        tout = self.timeout_sec if timeout_sec is None else timeout_sec
        cmd = [
            "timeout",
            str(tout),
            "v4l2-ctl",
            "-d",
            self.device,
            f"--set-fmt-video=width={self.width},height={self.height},pixelformat=MJPG",
            "--stream-mmap",
            "--stream-count=1",
            f"--stream-to={self._tmp}",
        ]
        try:
            subprocess.run(cmd, check=True, capture_output=True)
        except subprocess.CalledProcessError:
            return None

        frame = cv2.imread(str(self._tmp))
        self._last_capture_ms = (time.monotonic() - t0) * 1000.0
        if frame is None or frame.size == 0:
            return None
        self._frame_count += 1
        return frame

    def close(self) -> None:
        pass


class OpencvMjpegCapture:
    """OpenCV 常驻 VideoCapture；本板实测 ~55–80ms/帧。"""

    _READ_TIMEOUT_SEC = 2.5

    def __init__(
        self,
        device: str = "/dev/video0",
        width: int = 640,
        height: int = 480,
    ) -> None:
        if device.startswith("/dev/video"):
            try:
                self._idx = int(device.replace("/dev/video", ""))
            except ValueError:
                self._idx = 0
        else:
            self._idx = 0
        self.device = device
        self.width = width
        self.height = height
        self.backend = "opencv"
        self._backend_tag = "unknown"
        self._last_capture_ms = 0.0
        self._frame_count = 0
        self._fail_streak = 0
        self._cap: cv2.VideoCapture | None = None
        if not self._open_capture(prefer_v4l2=True):
            if not self._open_capture(prefer_v4l2=False):
                raise RuntimeError(f"OpenCV 无法打开 {device}")
        for _ in range(4):
            if self._cap is not None:
                self._cap.grab()

    @property
    def last_capture_ms(self) -> float:
        return self._last_capture_ms

    @property
    def estimated_hz(self) -> float:
        if self._last_capture_ms <= 0:
            return 0.0
        return 1000.0 / self._last_capture_ms

    def _open_capture(self, *, prefer_v4l2: bool) -> bool:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        apis: list[tuple[int | None, str]] = (
            [(cv2.CAP_V4L2, "v4l2"), (None, "default")]
            if prefer_v4l2
            else [(None, "default"), (cv2.CAP_V4L2, "v4l2")]
        )
        for api, tag in apis:
            cap = (
                cv2.VideoCapture(self._idx, api)
                if api is not None
                else cv2.VideoCapture(self._idx)
            )
            if not cap.isOpened():
                cap.release()
                continue
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, 30)
            self._cap = cap
            self._backend_tag = tag
            self.backend = f"opencv-{tag}"
            return True
        return False

    def reopen(self) -> bool:
        """首帧 select 超时后重开设备（本板常见）。"""
        for prefer_v4l2 in (True, False):
            if not self._open_capture(prefer_v4l2=prefer_v4l2):
                continue
            for _ in range(4):
                if self._cap is not None:
                    self._cap.grab()
            if self._try_read_once() is not None:
                self._fail_streak = 0
                return True
        return False

    def _try_read_once(self) -> np.ndarray | None:
        if self._cap is None or not self._cap.isOpened():
            return None
        t0 = time.monotonic()
        holder: list[np.ndarray | None] = [None]

        def _worker() -> None:
            try:
                ok, frame = self._cap.read()
            except cv2.error:
                return
            if ok and frame is not None and frame.size > 0:
                holder[0] = frame

        th = threading.Thread(target=_worker, daemon=True)
        th.start()
        th.join(self._READ_TIMEOUT_SEC)
        frame = holder[0]
        if frame is not None:
            self._last_capture_ms = (time.monotonic() - t0) * 1000.0
            self._frame_count += 1
            return frame
        return None

    def warmup(self, n: int = 2) -> bool:
        got = 0
        deadline = time.monotonic() + 15.0
        while got < n and time.monotonic() < deadline:
            if self.read() is not None:
                got += 1
            else:
                self.reopen()
                time.sleep(0.05)
        return got >= 1

    def read(self, timeout_sec: int | None = None) -> np.ndarray | None:
        _ = timeout_sec
        if self._cap is None or not self._cap.isOpened():
            if not self.reopen():
                return None
        for attempt in range(4):
            frame = self._try_read_once()
            if frame is not None:
                self._fail_streak = 0
                return frame
            self._fail_streak += 1
            if self._fail_streak >= 2:
                self.reopen()
            time.sleep(0.03 if attempt < 3 else 0.08)
        return None

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


class PipelinedCapture:
    """后台线程持续采帧；主线程 read() 立即取最新帧，与 YOLO 并行。"""

    def __init__(self, inner: V4L2MjpegCapture | OpencvMjpegCapture) -> None:
        self._inner = inner
        self.backend = f"pipelined-{inner.backend}"
        self._lock = threading.Lock()
        self._latest: np.ndarray | None = None
        self._frame_id = 0
        self._last_capture_ms = 0.0
        self._fail_streak = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._worker, name="cam-pipeline", daemon=True)
        self._thread.start()

    @property
    def last_capture_ms(self) -> float:
        return self._last_capture_ms

    @property
    def estimated_hz(self) -> float:
        if self._last_capture_ms <= 0:
            return 0.0
        return 1000.0 / self._last_capture_ms

    @property
    def frame_id(self) -> int:
        return self._frame_id

    def _worker(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                frame = self._inner.read(timeout_sec=2)
            except Exception:
                frame = None
            ms = (time.monotonic() - t0) * 1000.0
            if frame is not None:
                with self._lock:
                    self._latest = frame
                    self._last_capture_ms = ms
                    self._frame_id += 1
                self._fail_streak = 0
            else:
                self._fail_streak += 1
                if self._fail_streak >= 8 and hasattr(self._inner, "reopen"):
                    self._inner.reopen()
                    self._fail_streak = 0
                time.sleep(0.03)

    def warmup(self, n: int = 2) -> bool:
        deadline = time.monotonic() + 15.0
        while self._frame_id < n and time.monotonic() < deadline:
            time.sleep(0.05)
        return self._frame_id >= 1

    def read_latest(self) -> np.ndarray | None:
        with self._lock:
            if self._latest is None:
                return None
            return self._latest.copy()

    def read(self, timeout_sec: int | None = None) -> np.ndarray | None:
        tout = 8.0 if timeout_sec is None else float(timeout_sec)
        deadline = time.monotonic() + tout
        start_id = self._frame_id
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest is not None and self._frame_id > start_id:
                    return self._latest.copy()
            time.sleep(0.005)
        latest = self.read_latest()
        if latest is not None:
            return latest
        return None

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self._inner.close()


def _v4l2_wake(device: str, width: int, height: int) -> None:
    """单次 v4l2-ctl 唤醒设备，避免 OpenCV 首帧 select 长时间阻塞。"""
    tmp = Path(tempfile.gettempdir()) / "cam_wake.jpg"
    cmd = [
        "timeout",
        "4",
        "v4l2-ctl",
        "-d",
        device,
        f"--set-fmt-video=width={width},height={height},pixelformat=MJPG",
        "--stream-mmap",
        "--stream-count=1",
        f"--stream-to={tmp}",
    ]
    try:
        subprocess.run(cmd, check=False, capture_output=True)
    except Exception:
        pass


def open_fast_capture(
    device: str = "/dev/video0",
    width: int = 640,
    height: int = 480,
    *,
    backend: str = "auto",
    pipeline: bool = True,
) -> PipelinedCapture | OpencvMjpegCapture | V4L2MjpegCapture:
    """优先 OpenCV 常驻 + 后台流水线（本板 ~60ms/帧 vs v4l2 ~550ms）。"""
    _v4l2_wake(device, width, height)
    inner: OpencvMjpegCapture | V4L2MjpegCapture
    if backend in ("opencv", "auto"):
        try:
            inner = OpencvMjpegCapture(device=device, width=width, height=height)
            if pipeline:
                pip = PipelinedCapture(inner)
                if pip.warmup(n=1):
                    return pip
                pip.close()
            elif inner.warmup(n=1):
                return inner
        except Exception:
            if backend == "opencv":
                raise
    inner = V4L2MjpegCapture(device=device, width=width, height=height)
    if not inner.warmup(n=1):
        raise RuntimeError(
            f"摄像头 {device} 探针采帧失败：请停掉其它占用程序"
            "（run_static_test.sh live / run_collect.sh / 旧 YOLO 进程）后重试"
        )
    return PipelinedCapture(inner) if pipeline else inner


def blur_score(frame: np.ndarray) -> float:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())
