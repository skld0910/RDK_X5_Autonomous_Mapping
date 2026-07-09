#!/usr/bin/env bash
# RDK mapping teleop: latch keyboard + cmd_vel smoother (recommended for mapping).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis driver not running."
  echo "  Start T1: ${SCRIPT_DIR}/run_chassis.sh"
  exit 1
fi

cleanup() {
  if [ -n "${SMOOTHER_PID:-}" ] && kill -0 "${SMOOTHER_PID}" 2>/dev/null; then
    kill "${SMOOTHER_PID}" 2>/dev/null || true
    wait "${SMOOTHER_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if ! pgrep -f 'cmd_vel_smoother.py' >/dev/null; then
  echo "Starting cmd_vel smoother in background..."
  "${SCRIPT_DIR}/run_cmd_vel_smoother.sh" &
  SMOOTHER_PID=$!
  sleep 1
else
  echo "cmd_vel smoother already running."
fi

cat <<EOF
=== RDK mapping latch teleop (slow-scan fallback — optional) ===
  teleop speed=${TELEOP_SPEED} m/s  turn=${TELEOP_TURN} rad/s
  pipeline: latch keyboard -> /cmd_vel_teleop -> smoother -> /cmd_vel -> chassis

Driving tips:
  1. Press j/l ONCE to latch turn; press k to stop (no need to hold j/l)
  2. Prefer arc turns: u/o while moving forward
  3. Stop at corners with k before turning

Default mapping teleop (0.5 rad/s): ${SCRIPT_DIR}/run_teleop_calibrated.sh
Override slow scan: TELEOP_SPEED=0.08 TELEOP_TURN=0.22 $0
Ensure OLED Motor enable is ON. Ctrl+C to stop.
EOF

exec python3 "${SCRIPT_DIR}/mapping_teleop_latch.py" \
  --ros-args \
  -p "linear_speed:=${TELEOP_SPEED}" \
  -p "angular_speed:=${TELEOP_TURN}"
