#!/usr/bin/env bash
# Phase-3: TF tree + laser axis checks (official: odom_combined->base_footprint, base_footprint->laser).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

FAIL=0
pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
info() { echo "  INFO: $*"; }

echo "=== TF / laser verification (phase 3) ==="
echo ""

echo "--- Single fusion publisher ---"
FUSION=0
pgrep -f 'ekf_node' >/dev/null && FUSION=$((FUSION + 1))
pgrep -f 'odom_imu_fusion.py' >/dev/null && FUSION=$((FUSION + 1))
if [ "${FUSION}" -eq 1 ]; then
  pass "Exactly one fusion node (T1b)"
elif [ "${FUSION}" -eq 0 ]; then
  fail "T1b fusion not running"
else
  fail "Multiple fusion nodes — kill duplicates"
fi

if pgrep -f 'c30d_driver_node' >/dev/null; then
  if pgrep -af 'publish_tf:=false' >/dev/null 2>&1; then
    pass "T1 chassis publish_tf=false"
  else
    fail "T1 may publish odom TF — use run_chassis.sh --no-tf"
  fi
else
  info "T1 not running"
fi
echo ""

echo "--- odom_combined -> base_footprint ---"
TF_OUT=$(timeout 4 ros2 run tf2_ros tf2_echo odom_combined base_footprint 2>/dev/null | head -8 || true)
if echo "${TF_OUT}" | grep -q 'Translation'; then
  pass "odom_combined->base_footprint TF echo OK"
  echo "${TF_OUT}" | sed 's/^/    /'
else
  if timeout 4 ros2 topic echo /odom_combined --once 2>/dev/null | grep -q 'frame_id: odom_combined'; then
    pass "/odom_combined available (TF via EKF)"
  else
    fail "Cannot echo odom_combined->base_footprint"
  fi
fi
echo ""

echo "--- base_footprint -> laser (if T2/T3 static TF up) ---"
LASER_OUT=$(timeout 4 ros2 run tf2_ros tf2_echo base_footprint laser 2>/dev/null | head -8 || true)
if echo "${LASER_OUT}" | grep -q 'Translation'; then
  pass "base_footprint->laser TF echo OK"
  info "In RViz Fixed Frame=odom_combined: laser +X should point forward (REP-103)"
else
  info "base_footprint->laser not available (start T2/T3 for laser TF)"
fi
echo ""

echo "--- TF tree snapshot ---"
OUT="/tmp/rdk_tf_frames_$(date +%s).pdf"
if timeout 15 ros2 run tf2_tools view_frames 2>/tmp/view_frames.log; then
  if [ -f frames.pdf ]; then
    mv -f frames.pdf "${OUT}"
    pass "Saved TF tree: ${OUT}"
  else
    info "view_frames ran; check /tmp/view_frames.log"
  fi
else
  info "view_frames skipped or timed out (fusion-only stack is OK)"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "=== Phase 3 PASS ==="
  exit 0
fi
echo "=== Phase 3 FAIL ==="
exit 1
