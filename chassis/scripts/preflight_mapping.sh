#!/usr/bin/env bash
# Pre-flight checks before car SLAM mapping.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

PASS=0
FAIL=0

check() {
  local label="$1"
  local cmd="$2"
  if eval "${cmd}" >/dev/null 2>&1; then
    echo "[OK]   ${label}"
    PASS=$((PASS + 1))
  else
    echo "[FAIL] ${label}"
    FAIL=$((FAIL + 1))
  fi
}

echo "=== Mapping pre-flight ==="

check "ROS2 sourced" '[ -n "${ROS_DISTRO:-}" ]'
check "wheeltec workspace" '[ -f "${MAPPING_WHEELTEC_WS}/install/setup.bash" ]'
check "ydlidar workspace" '[ -f "${MAPPING_YDLIDAR_WS}/install/setup.bash" ]'
check "wheeltec_c30d_driver" 'ros2 pkg prefix wheeltec_c30d_driver'
check "ydlidar_ros2_driver" 'ros2 pkg prefix ydlidar_ros2_driver'
check "slam_toolbox" 'ros2 pkg prefix slam_toolbox'
check "pyserial" 'python3 -c "import serial"'
check "chassis symlink ${CHASSIS_PORT}" '[ -e "${CHASSIS_PORT}" ]'
check "lidar symlink ${LIDAR_PORT}" '[ -e "${LIDAR_PORT}" ]'
check "chassis port free" '! fuser "${CHASSIS_PORT}" >/dev/null 2>&1'
check "lidar port free" '! fuser "${LIDAR_PORT}" >/dev/null 2>&1'

echo ""
echo "Passed: ${PASS}  Failed: ${FAIL}"
if [ "${FAIL}" -gt 0 ]; then
  echo ""
  echo "Fix:"
  echo "  ${SCRIPT_DIR}/install_mapping_boot.sh   # first time"
  echo "  ${SCRIPT_DIR}/stop_car.sh               # release ports"
  echo "  ${SCRIPT_DIR}/detect_usb_ports.sh       # if udev symlinks missing"
  exit 1
fi
echo "Ready for mapping. Run: ${SCRIPT_DIR}/start_mapping.sh"
exit 0
