#!/usr/bin/env bash
# =============================================================================
# env.sh — 整合工程统一环境（所有入口脚本应 source 本文件）
#
# 作用：
#   1. 定义 RDK_AM_* 路径（vision / chassis / lidar / maps）
#   2. source TROS/ROS Humble + 两个 colcon install 空间
#   3. 设置 PYTHONPATH，使 vision/scripts 下 Python 能 import 根模块
#   4. 解析底盘/雷达串口（udev 符号链接优先于 car_ports.env）
#
# 用法（勿直接执行，应 source）：
#   source /path/to/RDK_X5_Autonomous_Mapping/scripts/env.sh
# =============================================================================
set +u

# --- 工程目录布局 ---
export RDK_AM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RDK_AM_VISION="${RDK_AM_ROOT}/vision"
export RDK_AM_CHASSIS="${RDK_AM_ROOT}/chassis"
export RDK_AM_LIDAR="${RDK_AM_ROOT}/lidar"
export RDK_AM_SCRIPTS="${RDK_AM_ROOT}/scripts"
export RDK_AM_CONFIG="${RDK_AM_ROOT}/config"
export RDK_AM_MAPS="${RDK_AM_ROOT}/maps"

# --- 兼容旧脚本里的变量名（camera / MOTOR_SCRIPTS 等） ---
export CAMERA_ROOT="${RDK_AM_VISION}"
export MOTOR_SCRIPTS="${RDK_AM_CHASSIS}/scripts"
export LIDAR_SCRIPTS="${RDK_AM_LIDAR}/scripts"
export CAR_PORTS_ENV="${RDK_AM_CONFIG}/car_ports.env"
export MAP_DIR="${RDK_AM_MAPS}"

# --- ROS / TROS：RDK 板用 TROS，VM 只有 ROS ---
if [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

if [ -f "${RDK_AM_CHASSIS}/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${RDK_AM_CHASSIS}/ros2_ws/install/setup.bash"
  export AMENT_PREFIX_PATH="${RDK_AM_CHASSIS}/ros2_ws/install/wheeltec_c30d_driver:${AMENT_PREFIX_PATH:-}"
  export PYTHONPATH="${RDK_AM_CHASSIS}/ros2_ws/install/wheeltec_c30d_driver/lib/python3.10/site-packages:${PYTHONPATH:-}"
fi

if [ -f "${RDK_AM_LIDAR}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${RDK_AM_LIDAR}/install/setup.bash"
  export AMENT_PREFIX_PATH="${RDK_AM_LIDAR}/install/ydlidar_x3_bridge:${RDK_AM_LIDAR}/install/ydlidar_ros2_driver:${AMENT_PREFIX_PATH:-}"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# --- USB 串口：固定 udev 名优先，否则读 config/car_ports.env ---
if [ -e /dev/wheeltec_controller ]; then
  export CHASSIS_PORT="/dev/wheeltec_controller"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  export CHASSIS_PORT="${CHASSIS_PORT:-/dev/ttyACM0}"
fi

if [ -e /dev/ydlidar ]; then
  export LIDAR_PORT="/dev/ydlidar"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  export LIDAR_PORT="${LIDAR_PORT:-/dev/ttyUSB0}"
fi

export PYTHONPATH="${RDK_AM_VISION}:${RDK_AM_VISION}/scripts:${PYTHONPATH:-}"

set -e