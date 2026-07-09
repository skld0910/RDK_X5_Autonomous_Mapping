#!/usr/bin/env bash
# =============================================================================
# run_chassis.sh — T1 底盘驱动（Wheeltec C30D + IMU）
#
# 发布：/imu, /odom；订阅：/cmd_vel
# 建图验收必须加 --no-tf：TF 由 T1b EKF 发布 odom_combined → base_footprint
#
# 前置：install_mapping_boot.sh（udev）；串口 CHASSIS_PORT 来自 mapping_env.sh
# =============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

require_car_ports_env || {
  echo "Hint: run ${SCRIPT_DIR}/install_mapping_boot.sh"
  exit 1
}

if is_c30d_driver_running; then
  echo "ERROR: T1 chassis already running — do not start again."
  pgrep -af 'wheeltec_c30d_driver/c30d_driver_node' 2>/dev/null | sed 's/^/  /' || true
  echo "  Use the existing terminal, or run: ${SCRIPT_DIR}/stop_car.sh  then restart T1 once."
  exit 1
fi

preflight_serial_port "${CHASSIS_PORT}" "Chassis" || {
  echo "  Port busy but no c30d_driver_node — zombie hold? Try: ${SCRIPT_DIR}/stop_car.sh"
  exit 1
}

PUBLISH_TF="true"
while [ $# -gt 0 ]; do
  case "$1" in
    --no-tf) PUBLISH_TF="false"; shift ;;
    -h|--help)
      echo "Usage: $0 [--no-tf]"
      echo "  --no-tf  Disable odom TF (use with T1b EKF for mapping)"
      exit 0
      ;;
    *) echo "Unknown option: $1"; exit 1 ;;
  esac
done

export CHASSIS_PORT
ORIENT_ENV="${SCRIPT_DIR}/../config/imu_orientation.env"
IMU_GZ_SIGN="1.0"
if [[ -f "${ORIENT_ENV}" ]]; then
  # shellcheck disable=SC1091
  source "${ORIENT_ENV}"
  IMU_GZ_SIGN="${IMU_GZ_SIGN:-1}"
fi
# ROS2 CLI passes bare integers as INTEGER; node declares imu_gz_sign as double.
if [[ "${IMU_GZ_SIGN}" != *.* ]]; then
  IMU_GZ_SIGN="${IMU_GZ_SIGN}.0"
fi
echo "Starting WHEELTEC C30D driver on ${CHASSIS_PORT} (publish_tf=${PUBLISH_TF}, imu_gz_sign=${IMU_GZ_SIGN}) ..."
exec ros2 launch wheeltec_c30d_driver wheeltec_robot.launch.py \
  publish_tf:=${PUBLISH_TF} \
  imu_gz_sign:=${IMU_GZ_SIGN}
