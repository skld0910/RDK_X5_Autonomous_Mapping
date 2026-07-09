#!/usr/bin/env bash
# Stop all car-related ROS2 nodes and release serial ports.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh" 2>/dev/null || true

echo "=== Stopping car nodes (chassis, lidar, SLAM, teleop) ==="

patterns=(
  'c30d_driver_node'
  'wheeltec_c30d_driver'
  'wheeltec_robot.launch.py'
  'robot_state_publisher'
  'ydlidar_ros2_driver_node'
  'x3_scan_node.py'
  'slam_toolbox'
  'online_async_launch.py'
  'teleop_twist_keyboard'
  'map_to_markers.py'
  'static_transform_publisher'
  'child-frame-id laser'
  'child-frame-id laser_frame'
  'odom_imu_fusion.py'
  'imu_bias_corrector.py'
  'imu_yaw_mapper.py'
  'ekf_node'
  'check_odom_turn.py'
  'cmd_vel_smoother.py'
  'mapping_teleop_latch.py'
)

for pat in "${patterns[@]}"; do
  if pgrep -f "${pat}" >/dev/null 2>&1; then
    echo "  stopping: ${pat}"
    pkill -f "${pat}" 2>/dev/null || true
  fi
done

sleep 1

for pat in "${patterns[@]}"; do
  if pgrep -f "${pat}" >/dev/null 2>&1; then
    echo "  force kill: ${pat}"
    pkill -9 -f "${pat}" 2>/dev/null || true
  fi
done

sleep 0.5

CHASSIS="${CHASSIS_PORT:-/dev/wheeltec_controller}"
LIDAR="${LIDAR_PORT:-/dev/ydlidar}"
for port in "${CHASSIS}" "${LIDAR}"; do
  if [ -e "${port}" ] && fuser "${port}" >/dev/null 2>&1; then
    echo "  WARN: ${port} still busy — wait 2s and retry stop"
    sleep 2
    fuser -k "${port}" 2>/dev/null || true
  fi
done

echo "Done. Next: ${SCRIPT_DIR}/start_mapping_official.sh  or  ${SCRIPT_DIR}/start_mapping.sh"
