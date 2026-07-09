#!/usr/bin/env bash
# Phase-4: post-remap validation helper — compare my_room vs my_room_v2.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

MAP_DIR="${MAP_DIR:-${HOME}/maps}"
OLD="${MAP_DIR}/my_room.pgm"
NEW="${MAP_DIR}/my_room_v2.pgm"
FAST="${MAP_DIR}/my_room_fast_turn.pgm"

echo "=== Remap validation (phase 4) ==="
echo ""
echo "Before driving:"
echo "  1. verify_mapped_mapping_ready.sh  (must PASS — mapped stack + motion alignment)"
echo "  2. verify_pre_remap.sh  (extended mapped checks)"
echo "  3. verify_stationary_yaw_drift.sh 30 0.5  (optional full 30s test)"
echo "  4. Full stack: T1(--no-tf) T1a-map(manual) T1b-map T2 T3 T4a T6"
echo "  4. Fast turn: run_teleop_mapping_fast.sh  OR  TELEOP_TURN=0.35 run_teleop_mapping.sh"
echo "  5. VM RViz Fixed Frame=map — arc turns (u/o), walls must stay fixed"
echo "  6. save_map.sh my_room_fast_turn  (or my_room_v2)"
echo ""

if ! pgrep -f 'async_slam_toolbox' >/dev/null; then
  echo "INFO: T3 SLAM not running — start mapping stack before save_map"
fi

if [ -f "${FAST}" ]; then
  echo "Found fast-turn map: ${FAST}"
  if [ -f "${OLD}" ]; then
    echo "Compare with baseline ${OLD} — corners should not pinwheel / gray-through-black"
  fi
  exit 0
fi

if [ -f "${NEW}" ]; then
  echo "Found new map: ${NEW}"
  if [ -f "${OLD}" ]; then
    echo "Found old map: ${OLD}"
    echo "Compare in RViz or image viewer:"
    echo "  - Old pinwheel: fan/rotated duplicate walls"
    echo "  - New: closed rectangle, no gray-through-black walls"
    OLD_SZ=$(wc -c < "${OLD}")
    NEW_SZ=$(wc -c < "${NEW}")
    echo "  File sizes: my_room=${OLD_SZ} bytes, my_room_v2=${NEW_SZ} bytes"
  else
    echo "No old my_room.pgm at ${OLD} — save baseline if needed"
  fi
  exit 0
fi

echo "my_room_fast_turn / my_room_v2 not saved yet."
echo "After remap: ${SCRIPT_DIR}/save_map.sh my_room_fast_turn"
echo "Or A/B diag first: ${SCRIPT_DIR}/test_turn_speed_ab.sh"
echo "Then re-run: $0"
exit 0
