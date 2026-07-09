#!/usr/bin/env bash
# Post fast-turn remap acceptance checklist (run on RDK after mapping).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== Fast-turn mapping acceptance ==="
echo ""
echo "Prerequisites:"
echo "  1. Rebuilt driver: colcon build --packages-select wheeltec_c30d_driver"
echo "  2. Full stack T1(--no-tf) T1b T2 T3 T4a"
echo "  3. T6: run_teleop_mapping_fast.sh  (arc u/o at corners)"
echo ""

FAIL=0
run_step() {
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

run_step "verify_pre_remap" "${SCRIPT_DIR}/verify_pre_remap.sh"
run_step "verify_car_slam" "${SCRIPT_DIR}/verify_car_slam.sh"

echo "--- save_map reminder ---"
echo "If mapping looks good in RViz (Fixed Frame=map, no pinwheel at corners):"
echo "  ${SCRIPT_DIR}/save_map.sh my_room_fast_turn"
echo "  ${SCRIPT_DIR}/validate_remap.sh"
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "=== Automated checks PASSED — save map when satisfied ==="
  exit 0
fi
echo "=== FAIL — fix above before save_map my_room_fast_turn ==="
exit 1
