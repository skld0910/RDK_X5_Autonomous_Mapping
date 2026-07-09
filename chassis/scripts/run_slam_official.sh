#!/usr/bin/env bash
# 官方 SLAM — wheeltec_slam_toolbox 等价（slam_toolbox + 官方 odom 帧）
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common_env.sh"

# 优先官方包
if ros2 pkg prefix wheeltec_slam_toolbox >/dev/null 2>&1; then
  echo "[官方] wheeltec_slam_toolbox online_async_launch.py"
  exec ros2 launch wheeltec_slam_toolbox online_async_launch.py
fi

SLAM_PARAMS="${SCRIPT_DIR}/mapper_params_wheeltec_official.yaml"
if [[ ! -f "${SLAM_PARAMS}" ]]; then
  SLAM_PARAMS="${SCRIPT_DIR}/../config/mapper_params_wheeltec_official.yaml"
fi
if [[ ! -f "${SLAM_PARAMS}" ]]; then
  SLAM_PARAMS="/root/workspace/ydlidar_ws/config/mapper_params_wheeltec_official.yaml"
fi

echo "[官方等价] slam_toolbox odom_frame=odom_combined"
exec ros2 launch slam_toolbox online_async_launch.py slam_params_file:=${SLAM_PARAMS}
