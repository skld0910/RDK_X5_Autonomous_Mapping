#!/usr/bin/env bash
# 官方键盘遥控 — wheeltec_robot_keyboard 优先；无包时用 teleop_twist_keyboard 慢速（官方文档 §9.1）
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common_env.sh"

if ros2 pkg prefix wheeltec_robot_keyboard >/dev/null 2>&1; then
  echo "[官方] wheeltec_robot_keyboard"
  exec ros2 run wheeltec_robot_keyboard wheeltec_keyboard
fi

echo "WARN: wheeltec_robot_keyboard not installed — official fallback teleop_twist_keyboard (slow scan)"
echo "  Install wheeltec_ros2 for full official keyboard."
echo "  Tips: linear <= 0.05 m/s, avoid long in-place spins; prefer forward + slight turn."
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard
