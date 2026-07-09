#!/usr/bin/env bash
# Verify T1b mapped IMU fusion: fused TF yaw should track /imu_mapped.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DURATION="${2:-3}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults
WZ="${1:-${TELEOP_TURN:-0.5}}"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "FAIL: T1 chassis not running."
  exit 1
fi

if ! pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "FAIL: T1a-map not running."
  echo "  Start: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh"
  exit 1
fi

if ! pgrep -f 'odom_imu_fusion.py' >/dev/null && ! pgrep -f 'ekf_node' >/dev/null; then
  echo "FAIL: T1b-map fusion not running."
  echo "  Start: ${SCRIPT_DIR}/run_odom_fusion_mapped.sh (T1 must use --no-tf)"
  exit 1
fi

echo "=== Mapped IMU fusion verification ==="
echo "  Requires clear area. Rotating wz=${WZ} for ${DURATION}s..."
echo "  Compares fused TF vs /imu_mapped (not raw /imu)."

TELEOP_WAS=0
if pgrep -f 'mapping_teleop_latch' >/dev/null; then
  TELEOP_WAS=1
  echo "  Pausing latch teleop for isolated turn test..."
  pkill -f 'mapping_teleop_latch' 2>/dev/null || true
  sleep 0.5
  ros2 topic pub /cmd_vel_teleop geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once 2>/dev/null || true
fi

sleep 1

LOG="$(mktemp)"
python3 "${SCRIPT_DIR}/check_odom_turn.py" "${WZ}" "${DURATION}" 2>&1 | tee "${LOG}"

if [ "${TELEOP_WAS}" -eq 1 ]; then
  echo "  Resume teleop: ${SCRIPT_DIR}/run_teleop_calibrated.sh"
fi

if grep -q 'RESULT: PASS' "${LOG}"; then
  echo "PASS: mapped IMU fusion verification"
  rm -f "${LOG}"
  exit 0
fi
if grep -q 'RESULT: OK' "${LOG}"; then
  echo "PASS: mapped IMU fusion acceptable"
  rm -f "${LOG}"
  exit 0
fi
if grep -q 'fused TF tracks mapped IMU' "${LOG}"; then
  echo "PASS: fused TF tracks mapped IMU"
  rm -f "${LOG}"
  exit 0
fi

echo "FAIL: mapped fusion not aligned — see log above"
rm -f "${LOG}"
exit 1
