#!/usr/bin/env bash
# Pre-remap gate: mapped stack checks before re-scanning.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "========================================"
echo "  Pre-remap checklist (mapped stack)"
echo "========================================"
echo ""

FAIL=0
run_check() {
  local name="$1"
  shift
  echo "--- ${name} ---"
  if "$@"; then
    echo "OK: ${name}"
  else
    echo "FAIL: ${name}"
    FAIL=1
  fi
  echo ""
}

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

run_check "Mapped alignment" "${SCRIPT_DIR}/verify_official_alignment.sh"
run_check "Mapped IMU fusion" "${SCRIPT_DIR}/verify_imu_fusion.sh"
run_check "Yaw mapping (4x90)" "${SCRIPT_DIR}/verify_yaw_mapping.sh"
run_check "Odom frame smoothness" "${SCRIPT_DIR}/verify_odom_frame_check.sh"
run_check "Stationary yaw drift (10s)" "${SCRIPT_DIR}/verify_stationary_yaw_drift.sh" 10 0.5

echo "--- Stack status ---"
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "OK: T1a-map imu_yaw_mapper running"
else
  echo "FAIL: T1a-map not running"
  FAIL=1
fi
if pgrep -f 'ekf_node' >/dev/null; then
  echo "OK: T1b-map using robot_localization EKF (mapped /imu_mapped)"
elif pgrep -f 'odom_imu_fusion.py' >/dev/null; then
  echo "OK: T1b-map using Python fusion"
else
  echo "FAIL: T1b-map not running"
  FAIL=1
fi

if [ "${FAIL}" -ne 0 ]; then
  echo "Fix failures above before remapping."
  exit 1
fi

echo "========================================"
echo "  Automated checks PASSED — ready to remap"
echo "========================================"
echo ""
echo "Remap steps (rectangle room, avoid pinwheel):"
echo "  1. stop_car.sh  then: start_mapping_official.sh"
echo "  2. VM RViz Fixed Frame=odom_combined — arc turn; model should spin smoothly"
echo "  3. Switch Fixed Frame=map; drive rectangle with arc turns at corners"
echo "  4. Press k to stop at each corner before turning"
echo "  5. save_map.sh my_room_v2  then compare with previous pinwheel map"
echo ""
echo "Diagnostics:"
echo "  ${SCRIPT_DIR}/verify_mapped_mapping_ready.sh  (full pre-scan gate)"
echo "  ${SCRIPT_DIR}/verify_stationary_yaw_drift.sh 30 0.5"
echo "  ${SCRIPT_DIR}/verify_odom_map_frame_diag.sh"
echo "  ${SCRIPT_DIR}/verify_tf_laser.sh"
echo "  ${SCRIPT_DIR}/validate_remap.sh"
echo ""
echo "Mapping teleop: ${SCRIPT_DIR}/run_teleop_calibrated.sh"
