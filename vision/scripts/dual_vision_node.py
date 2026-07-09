#!/usr/bin/env python3
"""双目标视觉入口 — bottle 与纸盒同等优先级（run-dual / T5）。

仅覆盖 _resolve_parallel_cruise()：
  DualCruiseJudge  → 本帧谁达标（比 strength，无固定 priority）
  DualCruiseDispatch → 调用父类 _execute_bottle_trigger / _execute_obstacle_trigger

主 FSM、绕障、YOLO 逻辑均在 vision_behavior_node.py，本文件保持薄包装。
"""

from __future__ import annotations

import sys
from pathlib import Path

CAMERA_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(CAMERA_ROOT))
sys.path.insert(0, str(SCRIPTS_ROOT))

import rclpy  # noqa: E402
from dual_vision.cruise_dispatch import DualCruiseDispatch  # noqa: E402
from dual_vision.cruise_judge import DualCruiseJudge  # noqa: E402
from obstacle_yolo import load_obstacle_config  # noqa: E402
from trash_bottle_yolo import load_trash_bottle_config, set_daemon  # noqa: E402
from vision_behavior_node import (  # noqa: E402
    VisionBehaviorNode,
    apply_master_motion_overrides,
    build_parser as base_build_parser,
    wait_for_imu_stream,
    wait_for_scan_stream,
)
from vision_detect import load_vision_behaviors_config  # noqa: E402
from yolo_bpu_daemon import YoloBpuDaemon  # noqa: E402

DUAL_ROOT = CAMERA_ROOT / "dual_vision"
DEFAULT_MASTER = DUAL_ROOT / "dual_behaviors.yaml"
DEFAULT_BOTTLE = DUAL_ROOT / "bottle" / "config" / "yolo_trash_bottle.yaml"


class DualVisionNode(VisionBehaviorNode):
    """仅覆盖巡航触发解析：判定/执行委托 dual_vision 模块，执行仍走父类 bottle/纸盒流程。"""

    def _resolve_parallel_cruise(self, frame_det, lx: float) -> bool:
        cand = DualCruiseJudge.resolve_equal(self, frame_det)
        if cand is None:
            return False
        radar_ok, radar_why = self._radar_gate_ok()
        if not radar_ok:
            self.get_logger().info(
                f"[dual] {cand.kind} 达标({cand.label}) 但雷达未达标: {radar_why}"
            )
            return False
        return DualCruiseDispatch.dispatch(self, cand, frame_det, radar_why)


def build_parser():
    p = base_build_parser()
    p.description = "双目标视觉：bottle + 纸盒同等优先级（dual_vision/）"
    p.set_defaults(master_config=DEFAULT_MASTER)
    return p


def main() -> int:
    args = build_parser().parse_args()
    master = load_vision_behaviors_config(args.master_config)

    beh = master.get("behaviors", {})
    bottle_path = args.bottle_config or CAMERA_ROOT / beh.get("bottle", {}).get(
        "config", DEFAULT_BOTTLE
    )
    obstacle_path = args.obstacle_config or CAMERA_ROOT / beh.get("obstacle", {}).get(
        "config", "config/yolo_obstacle.yaml"
    )

    if args.bottle_only:
        master.setdefault("behaviors", {})["obstacle"] = {"enabled": False}
    if args.obstacle_only:
        master.setdefault("behaviors", {})["bottle"] = {"enabled": False}

    bottle_cfg = load_trash_bottle_config(bottle_path)
    obstacle_cfg = load_obstacle_config(obstacle_path)
    apply_master_motion_overrides(bottle_cfg, master)

    cap_cfg = master.get("capture") or {}
    args.capture_backend = str(cap_cfg.get("backend", "auto"))
    args.capture_pipeline = bool(cap_cfg.get("pipeline", True))

    rclpy.init()
    if not args.dry_run and not args.mock_yolo:
        if not wait_for_imu_stream(8.0):
            print("ERROR: /imu 8s 内无数据", file=sys.stderr)
            rclpy.shutdown()
            return 1
        print("[OK] /imu 数据流正常")
        if not wait_for_scan_stream(8.0):
            print("ERROR: /scan 8s 内无数据", file=sys.stderr)
            rclpy.shutdown()
            return 1
        print("[OK] /scan 数据流正常")

    node = DualVisionNode(args, bottle_cfg, master, obstacle_cfg)
    if not args.mock_yolo:
        node.prepare_yolo_daemon()

    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor()
    node.set_executor(executor)
    executor.add_node(node)
    node.preload_detour_nodes()
    if not args.dry_run and not args.mock_yolo:
        node.schedule_runtime_watchdogs()
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C，停车")
        try:
            node._stop()
        except Exception:
            pass
    finally:
        node._teardown_detour(destroy=True)
        if node._yolo_daemon is not None:
            node._yolo_daemon.stop()
            set_daemon(None)
        try:
            if rclpy.ok():
                node.destroy_node()
                rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
