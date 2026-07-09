#!/usr/bin/env bash
# =============================================================================
# common_env.sh — save_map 等脚本的轻量环境
#
# 若在整合工程内：转调 ../scripts/env.sh（完整环境）
# 否则：回退旧 /root/workspace 分散路径
# =============================================================================
set +u
_integrated_env="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/scripts/env.sh"
if [ -f "${_integrated_env}" ] && [ -d "$(dirname "${_integrated_env}")/../lidar" ]; then
  # shellcheck disable=SC1091
  source "${_integrated_env}"
  set -e
  if [[ "${BASH_SOURCE[0]}" != "${0}" ]]; then return 0; else exit 0; fi
fi

if [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
source /root/workspace/ydlidar_ws/install/setup.bash 2>/dev/null || true
if [ -f /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export AMENT_PREFIX_PATH="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/wheeltec_c30d_driver:${AMENT_PREFIX_PATH:-}"
export PYTHONPATH="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/wheeltec_c30d_driver/lib/python3.10/site-packages:${PYTHONPATH:-}"
