"""双目标巡航判定 — bottle 与纸盒无固定优先级，按 strength 竞争。

peek_bottle / peek_obstacle 仅判断「本帧是否达标」，不执行动作。
resolve_equal：两者同时达标时取 strength 更高者（置信度或参考图 sim）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from vision_detect import obstacle_trigger_reason, obstacle_triggers, obstacle_ref_may_trigger
from trash_bottle_yolo import bottle_trigger_reason, bottle_triggers


@dataclass(frozen=True)
class CruiseCandidate:
    """一帧内某个目标的触发候选（尚未执行停车/绕障）。"""

    kind: str  # "bottle" | "obstacle"
    strength: float  # 用于双目标同时达标时的仲裁
    label: str       # 日志用：类名 + 原因


class DualCruiseJudge:
    """每帧并行 peek bottle / 纸盒；无固定先后顺序。"""

    @staticmethod
    def peek_bottle(node: Any, frame_det: Any) -> CruiseCandidate | None:
        if not node._bottle_enabled:
            return None
        if node._bottle_on_cooldown():
            return None
        if node._visual_latch_enabled and node._armed_kind is not None:
            return None

        det = frame_det.bottle
        if bottle_triggers(
            det,
            node.cfg,
            recheck=False,
            frame_width=node.args.width,
            frame_height=node.args.height,
            score_margin=node._bottle_score_margin,
        ):
            if not node._should_trigger_spin(
                det.bottle_score, det.bbox_h_ratio(node.args.height)
            ):
                return None
            node._bottle_ref_confirm_streak = 0
            cls = getattr(det, "matched_class", "bottle")
            why = bottle_trigger_reason(
                det,
                node.cfg,
                recheck=False,
                frame_width=node.args.width,
                frame_height=node.args.height,
                score_margin=node._bottle_score_margin,
            )
            return CruiseCandidate(
                "bottle", float(det.bottle_score), f"YOLO {cls} {why}"
            )

        ref = node._last_bottle_ref
        fallback_min, close_tag = node._bottle_ref_fallback_threshold(
            det, node._last_blur_score
        )
        if ref and ref.similarity >= fallback_min:
            need = int(node.cfg.get("confirm", {}).get("frames", 1))
            node._bottle_ref_confirm_streak += 1
            if node._bottle_ref_confirm_streak >= need:
                z = getattr(ref, "best_zoom", 1.0)
                tag = f"参考图直触({close_tag})" if close_tag else "参考图直触"
                return CruiseCandidate(
                    "bottle",
                    float(ref.similarity),
                    f"{tag} sim={ref.similarity:.3f} ({ref.best_name} z{z:.1f}x)",
                )
        else:
            node._bottle_ref_confirm_streak = 0
        return None

    @staticmethod
    def peek_obstacle(node: Any, frame_det: Any) -> CruiseCandidate | None:
        if not node._obstacle_enabled or node._obstacle_on_cooldown():
            return None
        if node._obstacle_trigger_blocked():
            return None
        if node._visual_latch_enabled and node._armed_kind is not None:
            return None

        hit = frame_det.obstacle
        if hit is not None and obstacle_triggers(
            hit,
            node.obstacle_cfg,
            confirm_streak=node._obstacle_confirm_streak,
            score_margin=node._obstacle_score_margin,
            frame_width=node.args.width,
            frame_height=node.args.height,
        ):
            node._ref_confirm_streak = 0
            why = obstacle_trigger_reason(
                hit,
                node.obstacle_cfg,
                score_margin=node._obstacle_score_margin,
                frame_width=node.args.width,
                frame_height=node.args.height,
            )
            return CruiseCandidate("obstacle", float(hit.score), f"YOLO {why}")

        ref = node._last_ref
        fallback_min, close_tag = node._obstacle_ref_fallback_threshold(
            frame_det, node._last_blur_score
        )
        if ref and ref.similarity >= fallback_min:
            ref_ok, ref_why = obstacle_ref_may_trigger(
                frame_det,
                node.obstacle_cfg,
                ref.similarity,
                fallback_min=fallback_min,
            )
            if ref_ok:
                need = int(
                    (node.obstacle_cfg.get("ref_match") or {}).get(
                        "confirm_frames",
                        node.obstacle_cfg.get("confirm", {}).get("frames", 1),
                    )
                )
                node._ref_confirm_streak += 1
                if node._ref_confirm_streak >= need:
                    z = getattr(ref, "best_zoom", 1.0)
                    tag = f"参考图兜底({close_tag})" if close_tag else "参考图兜底"
                    return CruiseCandidate(
                        "obstacle",
                        float(ref.similarity),
                        f"{tag} sim={ref.similarity:.3f} ({ref.best_name} z{z:.1f}x) {ref_why}",
                    )
            elif node._ref_confirm_streak == 0:
                node.get_logger().info(
                    f"[ref] 纸盒参考 sim={ref.similarity:.3f} 未触发: {ref_why}",
                    throttle_duration_sec=3.0,
                )
                node._ref_confirm_streak = 0
        else:
            node._ref_confirm_streak = 0
        return None

    @staticmethod
    def resolve_equal(node: Any, frame_det: Any) -> CruiseCandidate | None:
        """同等优先级：两者独立判定；同帧双达标时按置信度决胜（现场不会双目标同触）。"""
        obs = DualCruiseJudge.peek_obstacle(node, frame_det)
        bot = DualCruiseJudge.peek_bottle(node, frame_det)
        if obs is None and bot is None:
            return None
        if obs is not None and bot is not None:
            if obs.strength >= bot.strength:
                node.get_logger().info(
                    f"[dual] 同帧 bottle={bot.strength:.3f} vs 纸盒={obs.strength:.3f} "
                    f"→ 纸盒 ({obs.label})"
                )
                return obs
            node.get_logger().info(
                f"[dual] 同帧 bottle={bot.strength:.3f} vs 纸盒={obs.strength:.3f} "
                f"→ bottle ({bot.label})"
            )
            return bot
        return obs or bot
