#!/usr/bin/env bash
# =============================================================================
# mapping_env.sh — 建图/底盘/雷达脚本的公共环境（仅 source，勿直接执行）
#
# 路径自适配：
#   • 若检测到 ../lidar + ../vision 存在 → 整合工程 RDK_X5_Autonomous_Mapping
#   • 否则回退到旧分散路径 /root/workspace/ydlidar_ws 等
#
# 提供：CHASSIS_PORT、LIDAR_PORT、wait_for_topic_with_progress、preflight_serial_port
# =============================================================================
# shellcheck disable=SC2034

MAPPING_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
# 向上两级是否为整合工程根（含 lidar/ + vision/）
_integrated_root="$(cd "${MAPPING_SCRIPT_DIR}/../.." && pwd)"
if [ -d "${_integrated_root}/lidar/install" ] && [ -d "${_integrated_root}/vision" ]; then
  MAPPING_PROJECT_DIR="${_integrated_root}/chassis"
  MAPPING_YDLIDAR_WS="${_integrated_root}/lidar"
  CAR_PORTS_ENV="${_integrated_root}/config/car_ports.env"
else
  # 兼容未整合前的分散目录布局
  MAPPING_PROJECT_DIR="$(cd "${MAPPING_SCRIPT_DIR}/.." && pwd)"
  MAPPING_YDLIDAR_WS="/root/workspace/ydlidar_ws"
  CAR_PORTS_ENV="${CAR_PORTS_ENV:-/root/workspace/config/car_ports.env}"
fi
MAPPING_WHEELTEC_WS="${MAPPING_PROJECT_DIR}/ros2_ws"

set +u
if [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

if [ -f "${MAPPING_WHEELTEC_WS}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${MAPPING_WHEELTEC_WS}/install/setup.bash"
  export AMENT_PREFIX_PATH="${MAPPING_WHEELTEC_WS}/install/wheeltec_c30d_driver:${AMENT_PREFIX_PATH:-}"
fi

if [ -f "${MAPPING_YDLIDAR_WS}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${MAPPING_YDLIDAR_WS}/install/setup.bash"
  export AMENT_PREFIX_PATH="${MAPPING_YDLIDAR_WS}/install/ydlidar_x3_bridge:${MAPPING_YDLIDAR_WS}/install/ydlidar_ros2_driver:${AMENT_PREFIX_PATH:-}"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# Prefer udev fixed paths when symlinks exist.
if [ -e /dev/wheeltec_controller ]; then
  CHASSIS_PORT="/dev/wheeltec_controller"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  CHASSIS_PORT="${CHASSIS_PORT:-/dev/ttyACM0}"
fi

if [ -e /dev/ydlidar ]; then
  LIDAR_PORT="/dev/ydlidar"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  LIDAR_PORT="${LIDAR_PORT:-/dev/ttyUSB0}"
fi

export CHASSIS_PORT LIDAR_PORT

# Match the real driver binary only — avoid false positives from shell lines containing "c30d_driver_node".
is_c30d_driver_running() {
  pgrep -f 'wheeltec_c30d_driver/c30d_driver_node' >/dev/null 2>&1
}

wait_for_topic_with_progress() {
  local topic="$1"
  local timeout_sec="${2:-45}"
  local min_hz="${3:-0}"
  local i=0
  local hz_line=""

  while [ "${i}" -lt "${timeout_sec}" ]; do
    if ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
      echo "OK: ${topic} publishing"
      return 0
    fi
    hz_line="$(timeout 4 ros2 topic hz "${topic}" 2>&1 | grep -E 'average rate:' | tail -1 || true)"
    if [ -n "${hz_line}" ]; then
      if [ "${min_hz}" = "0" ] || echo "${hz_line}" | grep -qE 'average rate:'; then
        echo "OK: ${topic} publishing (${hz_line})"
        return 0
      fi
    fi
    if [ $((i % 5)) -eq 0 ]; then
      echo "  waiting ${topic} ... (${i}/${timeout_sec}s)"
    fi
    sleep 1
    i=$((i + 1))
  done
  echo "ERROR: ${topic} not publishing within ${timeout_sec}s"
  return 1
}

preflight_serial_port() {
  local port="$1"
  local label="$2"

  if [ ! -e "${port}" ]; then
    echo "ERROR: ${label} port ${port} does not exist."
    echo "  Run: ${MAPPING_SCRIPT_DIR}/install_mapping_boot.sh"
    echo "  Or:  ${MAPPING_SCRIPT_DIR}/detect_usb_ports.sh"
    return 1
  fi

  if fuser "${port}" >/dev/null 2>&1; then
    echo "ERROR: ${label} port ${port} is busy."
    echo "  Run: ${MAPPING_SCRIPT_DIR}/stop_car.sh"
    return 1
  fi
  return 0
}

require_car_ports_env() {
  if [ -z "${CHASSIS_PORT:-}" ] || [ -z "${LIDAR_PORT:-}" ]; then
    echo "ERROR: CHASSIS_PORT / LIDAR_PORT not set."
    echo "  Run: ${MAPPING_SCRIPT_DIR}/install_mapping_boot.sh"
    return 1
  fi
  return 0
}
