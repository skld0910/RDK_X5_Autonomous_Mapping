"""TROS BPU YOLO 常驻推理 daemon。

设计要点：
  - 独立 subprocess 跑 dnn_node_example + 独立 ROS 线程 spin
  - 主 vision 节点在 timer 里若再启第二 executor，会导致 /imu 订阅饿死
  - detect_bgr()：发一帧 Image → 等 PerceptionTargets 回调 → 解析全部 COCO 框

与 detect-tros（TROS feedback 冷启动 ~10s/帧）不同，本 daemon 用于实车 20Hz 巡航。
"""

from __future__ import annotations

import shutil
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

try:
    import rclpy
    from ai_msgs.msg import PerceptionTargets
    from cv_bridge import CvBridge
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    PerceptionTargets = None  # type: ignore
    Node = object  # type: ignore

DNN_PKG_CONFIG = Path("/opt/tros/humble/lib/dnn_node_example/config")
DEFAULT_WORK_DIR = Path("/tmp/trash_bottle_yolo")


@dataclass
class DaemonBottleResult:
    """单次 BPU 推理结果（含全部检测类，不仅 bottle）。"""

    bottle_score: float
    bbox: tuple[int, int, int, int] | None
    latency_ms: float
    all_types: list[tuple[str, float]]
    all_detections: list[tuple[str, float, tuple[int, int, int, int]]] = field(
        default_factory=list
    )
    timed_out: bool = False       # True = 等待回调超时，推理链路未就绪
    inference_ok: bool = False    # True = 收到 BPU 回调（即使 0 个目标也算成功）


def parse_all_from_targets(msg: PerceptionTargets) -> DaemonBottleResult:
    best_score = 0.0
    best_bbox: tuple[int, int, int, int] | None = None
    all_types: list[tuple[str, float]] = []
    all_dets: list[tuple[str, float, tuple[int, int, int, int]]] = []

    for target in msg.targets:
        for roi in target.rois:
            conf = float(roi.confidence)
            cls = str(roi.type or target.type or "")
            r = roi.rect
            bbox = (
                int(r.x_offset),
                int(r.y_offset),
                int(r.x_offset + r.width),
                int(r.y_offset + r.height),
            )
            all_types.append((cls, conf))
            all_dets.append((cls, conf, bbox))
            if cls == "bottle" and conf > best_score:
                best_score = conf
                best_bbox = bbox

    return DaemonBottleResult(best_score, best_bbox, 0.0, all_types, all_dets)


def parse_bottle_from_targets(msg: PerceptionTargets) -> DaemonBottleResult:
    return parse_all_from_targets(msg)


class YoloBpuDaemon:
    """后台常驻 dnn_node + 独立 ROS 线程收检测结果。"""

    def __init__(
        self,
        *,
        work_dir: Path = DEFAULT_WORK_DIR,
        image_topic: str = "/trash_bottle/image",
        det_topic: str = "/trash_bottle/detection",
        config_file: str = "config/yolov8workconfig.json",
    ) -> None:
        if not HAS_ROS:
            raise RuntimeError("需要 ROS2 + ai_msgs + cv_bridge")

        self._work_dir = work_dir
        self._image_topic = image_topic
        self._det_topic = det_topic
        self._config_file = config_file
        self._bridge = CvBridge()
        self._proc: subprocess.Popen | None = None
        self._latest: PerceptionTargets | None = None
        self._publish_mono = 0.0
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._executor: SingleThreadedExecutor | None = None
        self._own_node = False

        if not rclpy.ok():
            rclpy.init()
            self._own_node = True

        self._node = Node("yolo_bpu_daemon")
        self._pub = self._node.create_publisher(Image, image_topic, 10)
        self._sub = self._node.create_subscription(
            PerceptionTargets, det_topic, self._on_detection, 10
        )

        self._prepare_workdir()
        self._start_process()
        self._start_spin_thread()
        self._wait_ready(timeout_sec=15.0)

    def _prepare_workdir(self) -> None:
        self._work_dir.mkdir(parents=True, exist_ok=True)
        dst = self._work_dir / "config"
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(DNN_PKG_CONFIG, dst)

    def _start_process(self) -> None:
        cmd = (
            "set +u; source /opt/tros/humble/setup.bash; "
            f"cd {self._work_dir}; "
            "exec ros2 run dnn_node_example example --ros-args "
            f"-p feed_type:=1 "
            f"-p config_file:={self._config_file} "
            "-p is_shared_mem_sub:=0 "
            f"-p ros_img_topic_name:={self._image_topic} "
            f"-p msg_pub_topic_name:={self._det_topic} "
            "-p dump_render_img:=0 "
            "--log-level error"
        )
        self._proc = subprocess.Popen(
            ["bash", "-lc", cmd],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            text=True,
        )

    def _start_spin_thread(self) -> None:
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

    def _spin_loop(self) -> None:
        assert self._executor is not None
        while rclpy.ok() and self._proc is not None and self._proc.poll() is None:
            self._executor.spin_once(timeout_sec=0.01)

    def _wait_ready(self, timeout_sec: float) -> None:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._proc and self._proc.poll() is not None:
                err = self._proc.stderr.read() if self._proc.stderr else ""
                raise RuntimeError(f"YOLO daemon 启动失败: {err[-500:]}")
            time.sleep(0.2)
        time.sleep(1.0)

    def _on_detection(self, msg: PerceptionTargets) -> None:
        with self._lock:
            if time.monotonic() >= self._publish_mono:
                self._latest = msg
                self._ready.set()

    def detect_bgr(self, bgr: np.ndarray, timeout_sec: float = 0.35) -> DaemonBottleResult:
        t0 = time.monotonic()
        with self._lock:
            self._ready.clear()
            self._latest = None
            self._publish_mono = time.monotonic()

        ros_img = self._bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        ros_img.header.stamp = self._node.get_clock().now().to_msg()
        ros_img.header.frame_id = "camera"
        self._pub.publish(ros_img)

        if not self._ready.wait(timeout=timeout_sec):
            latency_ms = (time.monotonic() - t0) * 1000.0
            return DaemonBottleResult(
                0.0, None, latency_ms, [], timed_out=True, inference_ok=False
            )

        with self._lock:
            msg = self._latest

        latency_ms = (time.monotonic() - t0) * 1000.0
        if msg is None:
            return DaemonBottleResult(
                0.0, None, latency_ms, [], timed_out=False, inference_ok=False
            )

        out = parse_all_from_targets(msg)
        out.latency_ms = latency_ms
        out.timed_out = False
        out.inference_ok = True
        return out

    def detect_file(self, path: Path, timeout_sec: float = 0.5) -> DaemonBottleResult:
        bgr = cv2.imread(str(path))
        if bgr is None:
            raise RuntimeError(f"无法读取: {path}")
        return self.detect_bgr(bgr, timeout_sec=timeout_sec)

    def stop(self) -> None:
        if self._proc is not None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=2)
            self._proc = None

        if self._executor is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
            self._executor = None

        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None  # type: ignore[assignment]

        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None

        if self._own_node and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

    @property
    def alive(self) -> bool:
        return self._proc is not None and self._proc.poll() is None
