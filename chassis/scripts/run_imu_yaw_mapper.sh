#!/usr/bin/env bash
# DEPRECATED — Mahony dt fix + URDF static TF replace this layer.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${ALLOW_DEPRECATED_IMU_MAPPER:-}" != "1" ]]; then
  cat <<EOF
ERROR: imu_yaw_mapper is deprecated (workplace_qing aligned stack).

  Use official EKF instead:
    ${SCRIPT_DIR}/run_odom_fusion_official.sh

  Mahony fix: quaternion_solution.py SAMPLING_FREQ=20 + dt
  Mount angles: urdf/mini_4wd_robot.urdf laser_joint / gyro_joint

  To force old behavior (not recommended): ALLOW_DEPRECATED_IMU_MAPPER=1 $0
EOF
  exit 1
fi

# T1a-map: IMU yaw scale layer (/imu -> /imu_mapped). Start before T1b-map EKF.
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

MAP_ENV="${SCRIPT_DIR}/../config/imu_yaw_mapping.env"
ORIENT_ENV="${SCRIPT_DIR}/../config/imu_orientation.env"
FORCE=0
DETACH=0

usage() {
  cat <<EOF
Usage: $0 [--force] [--detach]

  --force  Replace running imu_yaw_mapper (default: exit if already running)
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

if [[ -f "${MAP_ENV}" ]]; then
  # shellcheck disable=SC1091
  source "${MAP_ENV}"
fi
# Preserve caller override (restart_mapped_orientation.sh trial) over imu_orientation.env
_OFFSET_FROM_CALLER="${IMU_YAW_OFFSET_DEG:-}"
if [[ -f "${ORIENT_ENV}" ]]; then
  # shellcheck disable=SC1091
  source "${ORIENT_ENV}"
fi
if [[ -n "${_OFFSET_FROM_CALLER}" ]]; then
  IMU_YAW_OFFSET_DEG="${_OFFSET_FROM_CALLER}"
fi

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running."
  echo "  Start T1 with: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  if [[ "${FORCE}" -eq 1 ]]; then
    echo "Stopping existing imu_yaw_mapper..."
    pkill -f 'imu_yaw_mapper.py' 2>/dev/null || true
    sleep 0.5
    if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
      pkill -9 -f 'imu_yaw_mapper.py' 2>/dev/null || true
      sleep 0.3
    fi
  else
    echo "ERROR: imu_yaw_mapper already running."
    echo "  Use: $0 --force   or: ${SCRIPT_DIR}/restart_mapped_orientation.sh"
    exit 1
  fi
fi

YAW_SCALE="${IMU_YAW_SCALE:-2.5714285714}"
YAW_OFFSET_DEG="${IMU_YAW_OFFSET_DEG:-0}"
# ROS2 CLI passes bare integers as INTEGER; node declares yaw_offset_deg as double.
YAW_OFFSET_PARAM="${YAW_OFFSET_DEG}"
if [[ "${YAW_OFFSET_PARAM}" == *.* ]]; then
  :
else
  YAW_OFFSET_PARAM="${YAW_OFFSET_PARAM}.0"
fi
INPUT_TOPIC="${IMU_MAP_INPUT:-imu}"
OUTPUT_TOPIC="${IMU_MAP_OUTPUT:-imu_mapped}"

echo "Starting IMU yaw mapper (${INPUT_TOPIC} -> ${OUTPUT_TOPIC}, scale=${YAW_SCALE}, offset=${YAW_OFFSET_DEG} deg)..."
echo "  Physical 90 deg ≈ raw 35 deg; offset aligns TF red axis to forward."

CMD=(python3 "${SCRIPT_DIR}/imu_yaw_mapper.py"
  --ros-args
  -p "input_topic:=${INPUT_TOPIC}"
  -p "output_topic:=${OUTPUT_TOPIC}"
  -p "yaw_scale:=${YAW_SCALE}"
  -p "yaw_offset_deg:=${YAW_OFFSET_PARAM}")

if [[ "${DETACH}" -eq 1 ]]; then
  nohup "${CMD[@]}" >/tmp/imu_yaw_mapper.log 2>&1 &
  echo "  detached pid=$!  log: /tmp/imu_yaw_mapper.log"
else
  exec "${CMD[@]}"
fi
