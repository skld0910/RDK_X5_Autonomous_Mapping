#!/usr/bin/env bash
# =============================================================================
# run_ydlidar_sdk.sh — T2 雷达驱动（YDLIDAR X3 官方 SDK）
#
# 发布：/scan（LaserScan，供 SLAM 与绕障 rect_detour 使用）
# 依赖：T1 不必先起，但验收流程建议在 T1b 之后、T3 之前启动
# 参数：lidar/src/ydlidar_ros2_driver/params/X3_rdk.yaml
# =============================================================================
set -eo pipefail

# 相对路径定位：本脚本在 lidar/scripts/，底盘 env 在 ../chassis/scripts/
_LIDAR_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${_LIDAR_SCRIPT_DIR}/.." && pwd)"
SCRIPT_DIR="$(cd "${WS}/../chassis/scripts" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
require_car_ports_env || {
  echo "Hint: run ${SCRIPT_DIR}/install_mapping_boot.sh"
  exit 1
}
preflight_serial_port "${LIDAR_PORT}" "Lidar" || exit 1

PARAMS="${WS}/src/ydlidar_ros2_driver/params/X3_rdk.yaml"

if pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "ERROR: ydlidar_ros2_driver already running."
  exit 1
fi

echo "Starting YDLIDAR SDK driver on ${LIDAR_PORT} ..."
exec ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node \
  --ros-args --params-file "${PARAMS}" -p port:="${LIDAR_PORT}"
