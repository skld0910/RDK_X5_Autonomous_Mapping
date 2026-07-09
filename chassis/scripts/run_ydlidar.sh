#!/usr/bin/env bash
# T2 雷达驱动
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_env.sh
source "${SCRIPT_DIR}/common_env.sh"

PARAMS="/root/workspace/ydlidar_ws/src/ydlidar_ros2_driver/params/X3_rdk.yaml"
echo "[T2] ydlidar params: ${PARAMS}"
exec ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node \
  --ros-args --params-file "${PARAMS}"
