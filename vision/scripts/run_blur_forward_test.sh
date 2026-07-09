#!/usr/bin/env bash
# 第一阶段动态验证：前进 → 15cm 停车 → 转 90°
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAMERA_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MOTOR_SCRIPTS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts"

usage() {
  cat <<EOF
用法: $0 [monitor|forward|help]

  monitor   只测摄像头采集频率（不发 cmd_vel）
  forward   完整动态验证（需另一终端先启底盘）
  help      显示本说明

动态验证步骤:
  1. 障碍物放在车前 >60cm，焦距已固定
  2. 终端1: ${MOTOR_SCRIPTS}/run_chassis.sh
  3. 终端2: $0 forward
  4. 小车慢速前进，S_blur 降至阈值以下时自动停车并转 90°

采集频率: v4l2 640x480 稳态约 1.8Hz（~540ms/帧），已按此限制车速。
EOF
}

run_monitor() {
  set +u
  if [ -f /opt/tros/humble/setup.bash ]; then source /opt/tros/humble/setup.bash
  elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
  set -e
  export PYTHONPATH="${CAMERA_ROOT}:${CAMERA_ROOT}/embodied_competition/code:${PYTHONPATH:-}"
  echo ">>> 连续采帧测频率（Ctrl+C 停）..."
  python3 - <<'PY'
import time
import sys
sys.path.insert(0, "/root/workspace/camera")
from capture_util import V4L2MjpegCapture

cap = V4L2MjpegCapture()
print("warmup...")
cap.warmup(2)
print("采帧中（稳态应 ~1.5-2.0 Hz）:")
for i in range(10):
    f = cap.read()
    if f is None:
        print(f"  {i}: FAIL")
    else:
        print(f"  {i}: OK  {cap.last_capture_ms:.0f}ms  ~{cap.estimated_hz:.2f} Hz")
PY
}

run_forward() {
  set +u
  if [ -f /opt/tros/humble/setup.bash ]; then source /opt/tros/humble/setup.bash
  elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
  if [ -f /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash ]; then
    source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
  fi
  set -e
  export PYTHONPATH="${CAMERA_ROOT}:${CAMERA_ROOT}/embodied_competition/code:${PYTHONPATH:-}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

  echo ">>> 确认: 另一终端已运行 run_chassis.sh"
  echo ">>> 障碍物在 >60cm，车前通道畅通"
  sleep 2
  exec python3 "${SCRIPT_DIR}/blur_forward_avoidance.py" "$@"
}

case "${1:-help}" in
  monitor) run_monitor ;;
  forward) shift; run_forward "$@" ;;
  help|-h|--help) usage ;;
  *) echo "未知子命令: $1"; usage; exit 1 ;;
esac
