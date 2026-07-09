#!/usr/bin/env bash
# Pre-flight checklist before motor test (run on RDK X5)
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS="${PROJECT_DIR}/ros2_ws"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/source_env.sh" 2>/dev/null || true

echo "=== WHEELTEC Motor Test Pre-flight ==="
PASS=0
FAIL=0

check() {
  if eval "$2" >/dev/null 2>&1; then
    echo "[OK]   $1"
    PASS=$((PASS + 1))
  else
    echo "[FAIL] $1"
    FAIL=$((FAIL + 1))
  fi
}

check "TROS/ROS2 sourced" "[ -n \"\${ROS_DISTRO:-}\" ] || source /opt/tros/humble/setup.bash 2>/dev/null"
check "Workspace built" "[ -f \"${WS}/install/setup.bash\" ]"
check "Serial symlink or device" "ls /dev/wheeltec_controller /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1"
check "pyserial installed" "python3 -c 'import serial'"
check "wheeltec_c30d_driver package" "ros2 pkg prefix wheeltec_c30d_driver"

echo ""
echo "Passed: ${PASS}  Failed: ${FAIL}"
if [ "${FAIL}" -gt 0 ]; then
  echo "Fix failures above, then run: bash scripts/run_chassis.sh"
  exit 1
fi
echo "Ready for motor test. Terminal A: bash scripts/run_chassis.sh"
echo "Terminal B: bash scripts/motor_test_forward.sh"
