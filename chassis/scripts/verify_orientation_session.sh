#!/usr/bin/env bash
# Session check after restart_mapped_orientation.sh — RDK automated + VM RViz steps.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ORIENT_ENV="${SCRIPT_DIR}/../config/imu_orientation.env"

ENV_OFFSET=""
if [[ -f "${ORIENT_ENV}" ]]; then
  ENV_OFFSET="$(grep -E '^IMU_YAW_OFFSET_DEG=' "${ORIENT_ENV}" | cut -d= -f2 | tr -d ' ')"
fi

echo "=== Orientation session check ==="
echo ""
echo "[RDK automated — triple verify]"
grep -E '^IMU_YAW_OFFSET_DEG=|^IMU_MOUNT_YAW_DEG=|^LASER_YAW=' "${ORIENT_ENV}" 2>/dev/null || true
echo ""
PROC="$(pgrep -af imu_yaw_mapper.py 2>/dev/null | head -1 || true)"
if [[ -z "${PROC}" ]]; then
  echo "FAIL: imu_yaw_mapper not running"
  echo "  Fix: ${SCRIPT_DIR}/restart_mapped_orientation.sh  (T1 must be running)"
  exit 1
fi
echo "Process: ${PROC}"
PROC_OFFSET="$(echo "${PROC}" | sed -n 's/.*yaw_offset_deg:=\([^ ]*\).*/\1/p')"
echo ""

TF_YAW="$("${SCRIPT_DIR}/verify_default_orientation.sh" 2>&1 | sed -n 's/.*TF yaw.*: \([-0-9.]*\) deg.*/\1/p' | head -1)"
if [[ -z "${TF_YAW}" ]]; then
  TF_YAW="(run: ros2 run tf2_ros tf2_echo odom_combined base_footprint)"
fi

echo "Summary:"
echo "  env file offset     = ${ENV_OFFSET:-?}"
echo "  process offset      = ${PROC_OFFSET:-?}"
echo "  TF yaw (degree)     = ${TF_YAW}"
echo ""

if [[ -n "${ENV_OFFSET}" && -n "${PROC_OFFSET}" ]]; then
  if [[ "${PROC_OFFSET}" == "${ENV_OFFSET}" || "${PROC_OFFSET}" == "${ENV_OFFSET}.0" ]]; then
    echo "OK: env and process offset match"
  else
    echo "WARN: process offset != env file — run restart_mapped_orientation.sh"
  fi
fi

echo ""
echo "[VM RViz — you must confirm visually]"
echo "  1. Fixed Frame = odom_combined  (NOT map)"
echo "  2. Car straight and still"
echo "  3. Red axis (X) parallel to physical front of car"
echo "  4. If still ~45 deg off, trial on RDK (car straight each time):"
echo "       ${SCRIPT_DIR}/restart_mapped_orientation.sh 90"
echo "       ${SCRIPT_DIR}/restart_mapped_orientation.sh 135"
echo "       ${SCRIPT_DIR}/restart_mapped_orientation.sh 45"
echo "     Each trial: pgrep and tf2_echo yaw MUST change to match trial value"
echo ""
echo "[After red axis OK — fresh map scan]"
echo "  ${SCRIPT_DIR}/prepare_fresh_map_scan.sh"
echo "  RViz Fixed Frame = map, teleop rescan"
echo "  If map upside-down: ydlidar X3_rdk.yaml reversion:true, then prepare_fresh_map_scan again"
