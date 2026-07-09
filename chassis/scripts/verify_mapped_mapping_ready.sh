#!/usr/bin/env bash
# One-command pre-scan gate for mapped mapping stack (PASS/FAIL).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FAIL=0

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

echo "========== Mapped mapping readiness (pre-scan) =========="
echo ""

echo "--- [1/5] Processes: T1 + T1a-map + T1b-map ---"
if pgrep -f 'c30d_driver_node' >/dev/null; then
  pass "T1 chassis running"
else
  fail "T1 chassis not running — run_chassis.sh --no-tf"
fi
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  pass "T1a-map imu_yaw_mapper running"
else
  fail "T1a-map not running — run_imu_yaw_mapper.sh"
fi
if pgrep -f 'ekf_node' >/dev/null || pgrep -f 'odom_imu_fusion.py' >/dev/null; then
  pass "T1b-map EKF/fusion running"
else
  fail "T1b-map not running — run_odom_fusion_mapped.sh"
fi
echo ""

echo "--- [2/5] Topics: /imu_mapped + /odom_combined ---"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
set +u
source /opt/tros/humble/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

check_hz() {
  local topic="$1"
  local min_hz="$2"
  local line
  line="$(timeout 8 ros2 topic hz "${topic}" 2>&1 | grep -E 'average rate:' | tail -1 || true)"
  if [ -n "${line}" ]; then
    local hz
    hz="$(echo "${line}" | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p')"
    if [ -n "${hz}" ] && awk "BEGIN {exit !(${hz} >= ${min_hz})}"; then
      pass "${topic} hz=${hz} (>= ${min_hz})"
    else
      fail "${topic} hz=${hz:-unknown} (need >= ${min_hz})"
    fi
  else
    fail "${topic} no hz within 8s"
  fi
}

check_hz /imu_mapped 10
check_hz /odom_combined 5
echo ""

echo "--- [3/5] Stationary yaw drift (10s, max 0.5 deg) ---"
if "${SCRIPT_DIR}/verify_stationary_yaw_drift.sh" 10 0.5; then
  pass "stationary yaw drift OK"
else
  fail "stationary yaw drift exceeded — stop robot and re-check T1a-map + T1b-map"
fi
echo ""

echo "--- [4/5] TF odom_combined -> base_footprint ---"
python3 <<'PY' || FAIL=1
import sys, time, rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('verify_mapped_tf')
buffer = Buffer()
TransformListener(buffer, node)
ok = False
deadline = time.time() + 8.0
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buffer.lookup_transform('odom_combined', 'base_footprint', rclpy.time.Time())
        ok = True
        break
    except Exception:
        time.sleep(0.2)
node.destroy_node()
rclpy.shutdown()
if ok:
    print('  PASS: TF odom_combined -> base_footprint readable')
else:
    print('  FAIL: TF odom_combined -> base_footprint missing')
    sys.exit(1)
PY
echo ""

echo "--- [5/6] Motion profile vs SLAM yaml ---"
if "${SCRIPT_DIR}/verify_mapping_motion_alignment.sh"; then
  pass "SLAM params aligned with mapping_motion_profile"
else
  fail "SLAM/motion param mismatch — fix before scanning"
fi
echo ""

echo "--- [6/6] RDK /map publishing (optional, requires T3 running) ---"
if pgrep -f 'async_slam_toolbox' >/dev/null; then
  if "${SCRIPT_DIR}/verify_rdk_map_publishing.sh" 8; then
    pass "RDK map publishing OK for VM RViz"
  else
    warn "RDK map not ready — VM RViz Map may show Resolution=0 until robot moves"
  fi
else
  echo "  SKIP: T3 not running — start run_slam_on_car.sh before VM RViz"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== READY TO SCAN (mapped stack) =========="
  echo ""
  echo "Optional manual check:"
  echo "  ${SCRIPT_DIR}/echo_yaw_dual.sh   # turn 90 deg: 朝向 +90, 累计 +90"
  echo "  ${SCRIPT_DIR}/verify_rdk_map_publishing.sh   # before VM RViz"
  echo "  VM: ${SCRIPT_DIR}/verify_vm_rviz_map.sh"
  echo ""
  echo "Start teleop:"
  echo "  ${SCRIPT_DIR}/run_teleop_calibrated.sh"
  exit 0
fi

echo "========== NOT READY — fix failures above =========="
exit 1
