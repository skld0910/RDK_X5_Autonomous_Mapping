#!/usr/bin/env bash
# End-to-end mapping acceptance: param alignment + stutter test + VM teleop + map checklist.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP_PGM="/root/workspace/maps/my_room.pgm"
STUTTER_OK=0
VM_OK=0
ODOM_OK=0

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults
PROFILE_WZ="$(grep -E '^angular_speed:' "${SCRIPT_DIR}/../config/mapping_motion_profile.yaml" | head -1 | awk '{print $2}')"
TEST_WZ="${PROFILE_WZ:-${TELEOP_TURN:-0.5}}"

echo "========================================"
echo "  Mapping acceptance (建图联动验收)"
echo "========================================"
echo ""

echo "--- [0/5] Mapped stack readiness ---"
if "${SCRIPT_DIR}/verify_yaw_mapping.sh" 2>&1 | tail -3; then
  YAW_MAP_OK=1
else
  YAW_MAP_OK=0
  echo "WARN: verify_yaw_mapping failed — fix T1a-map before mapping"
fi
echo ""

echo "--- [1/5] Motion param alignment ---"
if "${SCRIPT_DIR}/verify_mapping_motion_alignment.sh"; then
  ALIGN_OK=1
else
  ALIGN_OK=0
  echo "STOP: fix param mismatch before mapping."
  exit 1
fi
echo ""

echo "--- [2/5] Turn stutter test (RDK, needs T1 chassis) ---"
if pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "Running test_smooth_turn.sh ${TEST_WZ} 5 (car will rotate ~5s — clear area)..."
  if "${SCRIPT_DIR}/test_smooth_turn.sh" "${TEST_WZ}" 5 2>&1 | tee /tmp/test_smooth_turn.log | tail -5; then
    if grep -q 'rotation looks continuous' /tmp/test_smooth_turn.log; then
      echo "PASS: turn stutter test"
      STUTTER_OK=1
    elif grep -q 'STUTTER likely' /tmp/test_smooth_turn.log; then
      echo "FAIL: stutter detected — raise min_wz_out in profile + smoother + driver"
      STUTTER_OK=0
    else
      echo "WARN: inconclusive stutter test — check /tmp/test_smooth_turn.log"
    fi
  fi
else
  echo "SKIP: chassis not running — start T1 then re-run"
fi
echo ""

echo "--- [3/5] VM teleop readiness (ROS network) ---"
if [ -f "${SCRIPT_DIR}/vm_mapping_env.sh" ]; then
  # shellcheck disable=SC1091
  source "${SCRIPT_DIR}/vm_mapping_env.sh" 2>/dev/null || true
  if ros2 topic info /scan 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
    if "${SCRIPT_DIR}/verify_vm_teleop_ready.sh"; then
      VM_OK=1
    fi
  else
    echo "SKIP: /scan not visible (VM not on same ROS domain, or T2 not running)"
    echo "  On VM after RDK stack up: ${SCRIPT_DIR}/verify_vm_teleop_ready.sh"
  fi
else
  echo "SKIP: vm_mapping_env.sh missing"
fi
echo ""

echo "--- [4/5] Map quality checklist (after remapping) ---"
echo "Manual steps after VM teleop scan:"
echo "  1. T1a-map + T1b-map ON during scan (mapped /imu_mapped)"
echo "  2. Outer perimeter first, then interior; arc turns u/o at corners"
echo "  3. save_map.sh my_room  then inspect corners in RViz / ${MAP_PGM}"
echo "  4. Gray-through-walls at corners should be reduced vs previous map"
if [ -f "${MAP_PGM}" ]; then
  echo "  Existing map: ${MAP_PGM} ($(wc -c < "${MAP_PGM}") bytes) — compare after rescan"
fi
echo ""

echo "========================================"
echo "  Summary"
echo "========================================"
echo "  Param alignment:  $([ "${ALIGN_OK:-0}" = 1 ] && echo PASS || echo FAIL)"
echo "  Stutter test:     $([ "${STUTTER_OK}" = 1 ] && echo PASS || echo SKIP/FAIL)"
echo "  VM teleop ready:  $([ "${VM_OK}" = 1 ] && echo PASS || echo SKIP/FAIL)"
echo "  Map quality:      MANUAL — rescan and compare ${MAP_PGM}"
echo ""
if [ "${STUTTER_OK}" = 1 ] && [ "${VM_OK}" = 1 ]; then
  echo "Ready to map from VM: ${SCRIPT_DIR}/run_teleop_mapping_vm.sh"
  exit 0
fi
echo "Complete skipped steps above, then re-run: $0"
exit 0
