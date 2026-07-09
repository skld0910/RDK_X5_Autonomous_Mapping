"""双目标巡航执行 — Judge 选出候选后，转调父类已有触发函数。

不重复实现 bottle 转圈/绕障逻辑，保证与单目标 run 行为一致。
"""

from __future__ import annotations

from typing import Any

from dual_vision.cruise_judge import CruiseCandidate


class DualCruiseDispatch:
    @staticmethod
    def dispatch(
        node: Any,
        cand: CruiseCandidate,
        frame_det: Any,
        radar_why: str,
    ) -> bool:
        node.get_logger().warn(
            f"[dual] 执行 {cand.kind} strength={cand.strength:.3f} ({cand.label}) "
            f"({radar_why})"
        )
        if cand.kind == "obstacle":
            node._ref_confirm_streak = 0
            ref_arg = (
                node._last_ref
                if cand.label.startswith("参考图") and node._last_ref
                else None
            )
            return node._execute_obstacle_trigger(
                frame_det, radar_why, ref=ref_arg
            )

        node._bottle_ref_confirm_streak = 0
        ref_arg = (
            node._last_bottle_ref
            if cand.label.startswith("参考图") and node._last_bottle_ref
            else None
        )
        return node._execute_bottle_trigger(
            frame_det.bottle, radar_why, ref=ref_arg
        )
