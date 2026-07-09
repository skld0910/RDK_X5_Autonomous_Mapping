#!/usr/bin/env bash
# 第二阶段：直线巡航 + 矩形折线绕障（雷达主决策 + IMU 转弯）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAMERA_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MOTOR_SCRIPTS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts"
YDLIDAR_SCRIPTS="/root/workspace/ydlidar_ws/scripts"

usage() {
  cat <<EOF
用法: $0 [fixed|radar|dry|help] [-- 额外参数传给 rect_detour_node.py]

  fixed  固定距离开环（默认，50cm×2 + 横向/航向修补）→ rect_detour_fixed.yaml
  radar  雷达 rm/rl 判据绕障 → rect_detour.yaml
  dry    固定模式 + 只打日志不发速度
  help   本说明

前置:
  终端1: ${MOTOR_SCRIPTS}/run_chassis.sh
  终端2: ${YDLIDAR_SCRIPTS}/run_ydlidar_sdk.sh
  终端3: $0 fixed

状态: ros2 topic echo /rect_detour/state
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

run_node() {
  local extra=()
  if [ "${1:-}" = "--" ]; then shift; extra=("$@"); fi
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${PYTHONPATH:-}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  echo ">>> 确认: run_chassis.sh + run_ydlidar_sdk.sh 已运行"
  echo ">>> 车前通道畅通，障碍物距车 >0.8m 再启动"
  sleep 2
  local missing=()
  for t in /imu /odom /scan; do
    if ! timeout 3 ros2 topic info "$t" >/dev/null 2>&1; then
      missing+=("$t")
    fi
  done
  if [ ${#missing[@]} -gt 0 ]; then
    echo "ERROR: 以下话题未发布: ${missing[*]}"
    echo "  T1 底盘: ${MOTOR_SCRIPTS}/run_chassis.sh"
    echo "  T2 雷达: ${YDLIDAR_SCRIPTS}/run_ydlidar_sdk.sh"
    exit 1
  fi
  exec python3 "${SCRIPT_DIR}/rect_detour_node.py" "${extra[@]}"
}

case "${1:-fixed}" in
  fixed|run)
    shift
    run_node -- --config "${CAMERA_ROOT}/config/rect_detour_fixed.yaml" "$@"
    ;;
  radar)
    shift
    run_node -- --config "${CAMERA_ROOT}/config/rect_detour.yaml" "$@"
    ;;
  dry)
    shift
    run_node -- --config "${CAMERA_ROOT}/config/rect_detour_fixed.yaml" --dry-run "$@"
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    echo "未知子命令: $1"
    usage
    exit 1
    ;;
esac
