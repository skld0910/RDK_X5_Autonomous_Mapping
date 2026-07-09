#!/usr/bin/env bash
# Phase-0: separate odom-frame vs map-frame rotation issues (RDK-side automated check).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

FAIL=0
pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
info() { echo "  INFO: $*"; }

echo "=== Odom vs Map frame diagnosis (phase 0) ==="
echo ""
echo "Manual RViz checks (VM):"
echo "  1) Fixed Frame=odom_combined, T1+T1b only: robot model should spin smoothly when turning"
echo "  2) Fixed Frame=map,  T3 running: walls stay fixed; only robot icon rotates"
echo ""

echo "--- Process checks ---"
if pgrep -f 'c30d_driver_node' >/dev/null; then
  if pgrep -af 'wheeltec_c30d_driver.publish_tf:=false' >/dev/null 2>&1 || \
     pgrep -af 'publish_tf:=false' >/dev/null 2>&1 || \
     [ "$(ros2 param get /wheeltec_c30d_driver publish_tf 2>/dev/null | awk '{print $NF}')" = "False" ]; then
    pass "T1 chassis running with publish_tf=false"
  else
    fail "T1 running but publish_tf may be true — use: run_chassis.sh --no-tf"
  fi
else
  fail "T1 chassis not running"
fi

if pgrep -f 'ekf_node' >/dev/null; then
  pass "T1b EKF fusion running"
elif pgrep -f 'odom_imu_fusion.py' >/dev/null; then
  pass "T1b Python fusion running"
else
  fail "T1b fusion not running"
fi

if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  pass "T1a-map IMU yaw mapper running"
else
  fail "T1a-map not running — mapping requires run_imu_yaw_mapper.sh (not raw /imu EKF)"
fi

if pgrep -f 'imu_bias_corrector.py' >/dev/null; then
  info "T1a bias corrector running (optional, separate from T1a-map)"
fi

if pgrep -f 'async_slam_toolbox' >/dev/null; then
  pass "T3 SLAM running (map-frame test possible)"
else
  info "T3 SLAM not running (odom-frame test only)"
fi
echo ""

echo "--- TF odom_combined -> base_footprint ---"
if timeout 4 ros2 topic echo /odom_combined --once 2>/dev/null | grep -q 'frame_id: odom_combined'; then
  pass "/odom_combined published with frame_id=odom_combined"
elif timeout 4 ros2 run tf2_ros tf2_echo odom_combined base_footprint 2>/dev/null | head -5 | grep -q 'Translation'; then
  pass "odom_combined->base_footprint TF available"
else
  fail "No fused TF or /odom_combined — check T1b"
fi
echo ""

echo "--- Fused vs wheel yaw during brief turn ---"
if pgrep -f 'c30d_driver_node' >/dev/null && \
   { pgrep -f 'ekf_node' >/dev/null || pgrep -f 'odom_imu_fusion.py' >/dev/null; }; then
  "${SCRIPT_DIR}/verify_imu_fusion.sh" && pass "Fusion tracks mapped IMU at profile angular speed" || {
    fail "Fusion verification failed — map rotation likely odom/IMU issue"
  }
else
  info "Skip turn test — start T1(--no-tf) + T1b first"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "=== Phase 0 PASS (automated) ==="
  echo "If map still rotates in RViz Fixed Frame=map, re-check after verify_pre_remap.sh"
  exit 0
fi

echo "=== Phase 0 FAIL — fix items above before remapping ==="
exit 1
