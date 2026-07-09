#!/usr/bin/env bash
# Closed-loop 90 deg turn calibration — odom_combined TF (official SLAM frame).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

ANGLE=90.0
WZ=-0.12
TOL=2.0
CW=0

usage() {
  cat <<EOF
Usage: $0 [--angle DEG] [--wz RAD_S] [--cw] [--tol DEG]

  Closed-loop in-place turn on odom_combined->base_footprint (requires T1+T1a-map+T1b-map).
  Default: clockwise 90 deg at wz=-0.12 rad/s, 20 Hz /cmd_vel.

Examples:
  $0
  $0 --wz -0.12
  $0 --wz -0.22
  $0 --angle 90 --cw --wz -0.15
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --angle) ANGLE="$2"; shift 2 ;;
    --wz) WZ="$2"; shift 2 ;;
    --cw) CW=1; shift ;;
    --tol) TOL="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if [ "${CW}" -eq 1 ] && [ "${WZ}" -gt 0 ] 2>/dev/null; then
  WZ="-${WZ}"
fi

if ! is_c30d_driver_running; then
  echo "ERROR: T1 chassis not running."
  echo "  Start: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if ! pgrep -f 'ekf_filter_node' >/dev/null && ! pgrep -f '/ekf_node' >/dev/null; then
  echo "ERROR: T1b-map EKF not running."
  echo "  Start: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh  (T1a-map)"
  echo "  Start: ${SCRIPT_DIR}/run_odom_fusion_mapped.sh  (T1b-map)"
  exit 1
fi

if ! pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: T1a-map not running."
  echo "  Start: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh"
  exit 1
fi

echo "=== 90 deg closed-loop turn calibration ==="
echo "  Clear area. Motor enable ON. Robot still for gyro bias after T1 start."
echo "  target=${ANGLE} deg  wz=${WZ} rad/s  tol=${TOL} deg"
echo "  Publishing /cmd_vel at 20 Hz (official stack, no smoother)."
echo ""
sleep 2

exec python3 "${SCRIPT_DIR}/turn_to_angle.py" \
  --angle "${ANGLE}" \
  --wz "${WZ}" \
  --tol "${TOL}"
