#!/usr/bin/env bash
# DEPRECATED — use run_odom_fusion_official.sh (/imu direct to EKF).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${ALLOW_DEPRECATED_IMU_MAPPER:-}" != "1" ]]; then
  echo "ERROR: run_odom_fusion_mapped.sh is deprecated."
  echo "  Use: ${SCRIPT_DIR}/run_odom_fusion_official.sh"
  exit 1
fi

# T1b-map: EKF fusion using /imu_mapped (requires T1a-map imu_yaw_mapper).
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/common_env.sh"

FORCE=0
DETACH=0

usage() {
  cat <<EOF
Usage: $0 [--force] [--detach]

  --force  Replace running EKF fusion (default: exit if already running)
  --detach Start in background (for restart_mapped_orientation.sh)
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --force) FORCE=1; shift ;;
    --detach) DETACH=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running. Start T1: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if ! pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: IMU yaw mapper not running."
  echo "  Start T1a-map: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh"
  exit 1
fi

if pgrep -f 'odom_imu_fusion.py' >/dev/null || pgrep -f 'ekf_node' >/dev/null; then
  if [[ "${FORCE}" -eq 1 ]]; then
    echo "Stopping existing fusion..."
    pkill -f 'odom_imu_fusion.py' 2>/dev/null || true
    pkill -f 'ekf_node' 2>/dev/null || true
    sleep 0.5
    if pgrep -f 'ekf_node' >/dev/null; then
      pkill -9 -f 'ekf_node' 2>/dev/null || true
      sleep 0.3
    fi
  else
    echo "ERROR: fusion already running."
    echo "  Use: $0 --force   or: ${SCRIPT_DIR}/restart_mapped_orientation.sh"
    exit 1
  fi
fi

EKF_YAML="${SCRIPT_DIR}/../config/ekf_wheeltec_yaw_mapped.yaml"
if [[ ! -f "${EKF_YAML}" ]]; then
  EKF_YAML="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/config/ekf_wheeltec_yaw_mapped.yaml"
fi

echo "[Mapped EKF] /odom + /imu_mapped -> /odom_combined"
echo "[Mapped EKF] params: ${EKF_YAML}"
echo "NOTE: T1 must use publish_tf:=false; revert with run_odom_fusion.sh + raw /imu"
echo "Wait ~3s after start for odom_combined TF to stabilize before opening T3 SLAM."

CMD=(ros2 run robot_localization ekf_node --ros-args
  --params-file "${EKF_YAML}"
  -r odometry/filtered:=odom_combined)

if [[ "${DETACH}" -eq 1 ]]; then
  nohup "${CMD[@]}" >/tmp/ekf_mapped.log 2>&1 &
  echo "  detached pid=$!  log: /tmp/ekf_mapped.log"
else
  exec "${CMD[@]}"
fi
