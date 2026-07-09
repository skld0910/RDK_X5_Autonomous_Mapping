#!/usr/bin/env bash
# Default mapping teleop: calibrated 0.5 rad/s (same speed as IMU yaw mapping scale).
# Direct /cmd_vel — hold j/l continuously; no latch/smoother.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults

CFG="${SCRIPT_DIR}/../config/calibrated_turn.env"
if [ -f "${CFG}" ]; then
  # shellcheck disable=SC1090
  source "${CFG}"
fi

SPEED="${TELEOP_SPEED}"
TURN="${TELEOP_TURN:-${CALIBRATED_TURN:-0.5}}"

if ! is_c30d_driver_running; then
  echo "ERROR: chassis not running. Start T1: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

cat <<EOF
=== Mapping teleop (calibrated speed, default for scan) ===
  linear speed=${SPEED} m/s  turn=${TURN} rad/s
  pipeline: keyboard -> /cmd_vel -> chassis (no smoother)

Driving tips:
  1. HOLD j/l continuously while turning — no latch; do not tap-release
  2. Prefer arc turns u/o at corners
  3. Stop with k before turning at corners
  4. Speed matches IMU yaw mapping calibration (0.5 rad/s)

Slow/latch fallback: ${SCRIPT_DIR}/run_teleop_mapping.sh  (TELEOP_TURN=0.22)
Ensure OLED Motor enable is ON. Ctrl+C to stop.
EOF

if [ ! -f "${CFG}" ]; then
  echo "  WARN: ${CFG} missing — using profile turn=${TURN}"
fi

exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p "speed:=${SPEED}" -p "turn:=${TURN}"
