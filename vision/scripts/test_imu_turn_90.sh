#!/usr/bin/env bash
# IMU 闭环转 90° 单独测试 — 自动 source ROS/TROS
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MOTOR_SCRIPTS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts"

set +u
if [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo "[FAIL] 未找到 ROS/TROS setup.bash"
  exit 1
fi
if [ -f /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
fi
set -e

export PYTHONPATH="/root/workspace/camera:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo ">>> 请确认另一终端已运行: ${MOTOR_SCRIPTS}/run_chassis.sh"
sleep 1
exec python3 "${SCRIPT_DIR}/test_imu_turn_90.py" "$@"
