#!/usr/bin/env bash
# P2-1：实时打印 d_front / d_left / d_right（需底盘 + 雷达已启动）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAMERA_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MOTOR_SCRIPTS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts"
YDLIDAR_SCRIPTS="/root/workspace/ydlidar_ws/scripts"

usage() {
  cat <<EOF
用法: $0 [help]

实时打印雷达扇区距离，用于标定 rect_detour.yaml 阈值。

前置（两个终端）:
  终端1: ${MOTOR_SCRIPTS}/run_chassis.sh
  终端2: ${YDLIDAR_SCRIPTS}/run_ydlidar_sdk.sh

本脚本（终端3）:
  $0

将障碍物放在车前，观察 d_front 降至 D_detect(0.55m) 时是否标记 [STOP]。
EOF
}

source_ros() {
  set +u
  if [ -f /opt/tros/humble/setup.bash ]; then source /opt/tros/humble/setup.bash
  elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
  if [ -f /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash ]; then
    source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
  fi
  if [ -f /root/workspace/ydlidar_ws/install/setup.bash ]; then
    source /root/workspace/ydlidar_ws/install/setup.bash
  fi
  set -e
}

case "${1:-run}" in
  help|-h|--help) usage ;;
  run)
    source_ros
    export PYTHONPATH="${CAMERA_ROOT}:${PYTHONPATH:-}"
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
    echo ">>> 确认: run_chassis.sh + run_ydlidar_sdk.sh 已运行"
    sleep 1
    exec python3 "${SCRIPT_DIR}/scan_geometry_monitor.py" "$@"
    ;;
  *)
    echo "未知子命令: $1"
    usage
    exit 1
    ;;
esac
