#!/usr/bin/env bash
# RDK-side: verify SLAM is publishing /map (run while T3 is up).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
WAIT_SEC="${1:-8}"
FAIL=0

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
set +u
source /opt/tros/humble/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "========== RDK map publishing check =========="
echo ""

echo "--- SLAM process ---"
if pgrep -f 'async_slam_toolbox' >/dev/null; then
  pass "slam_toolbox running (T3)"
else
  fail "async_slam_toolbox not running — start: ${WS_YDLIDAR}/scripts/run_slam_on_car.sh"
fi

if pgrep -f 'map_to_markers.py' >/dev/null; then
  pass "map_to_markers.py running"
else
  warn "map_to_markers.py not running (VM MapMarkers may be empty)"
fi
echo ""

echo "--- /map topic ---"
if ros2 topic info /map 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
  pass "/map has publisher"
else
  fail "/map has no publisher — T3 SLAM not publishing map"
fi

line="$(timeout "${WAIT_SEC}" ros2 topic hz /map 2>&1 | grep -E 'average rate:' | tail -1 || true)"
if [ -n "${line}" ]; then
  hz="$(echo "${line}" | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p')"
  pass "/map hz=${hz}"
else
  warn "/map no hz in ${WAIT_SEC}s (map may be empty until robot moves)"
fi
echo ""

echo "--- Map content (check_map_status) ---"
if python3 "${WS_YDLIDAR}/scripts/check_map_status.py" "${WAIT_SEC}"; then
  pass "map has exploration data"
else
  warn "map empty or not received — move robot slowly 30-60s then re-run"
  FAIL=1
fi
echo ""

echo "--- Recent SLAM errors (queue full / TF extrapolation) ---"
LOG_HINT=""
if [ -d "${HOME}/.ros/log" ]; then
  LOG_HINT="$(find "${HOME}/.ros/log" -name '*.log' -mmin -30 2>/dev/null \
    | xargs grep -l -E 'queue is full|extrapolation' 2>/dev/null | head -1 || true)"
fi
if [ -n "${LOG_HINT}" ]; then
  warn "Found SLAM TF/queue errors in recent log — restart T3 after EKF stable"
  grep -E 'queue is full|extrapolation' "${LOG_HINT}" 2>/dev/null | tail -3 | sed 's/^/    /' || true
  FAIL=1
else
  pass "no recent queue full / extrapolation in ~/.ros/log (last 30 min)"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== RDK map publishing OK =========="
  echo "VM: start RViz after this PASS; run verify_vm_rviz_map.sh on VM"
  exit 0
fi

echo "========== RDK map publishing NEEDS ATTENTION =========="
echo "  1. Ensure T1a-map + T1b-map ran 5s before T3"
echo "  2. Restart T3: ${WS_YDLIDAR}/scripts/run_slam_on_car.sh"
echo "  3. Move robot slowly; re-run: $0"
exit 1
