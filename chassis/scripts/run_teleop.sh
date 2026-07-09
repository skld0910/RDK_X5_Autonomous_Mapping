#!/usr/bin/env bash
# Keyboard teleop for Wheeltec chassis (requires T1 run_chassis.sh).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis driver not running."
  echo "  Start T1: ${SCRIPT_DIR}/run_chassis.sh"
  exit 1
fi

if ! ros2 topic info /cmd_vel 2>/dev/null | grep -q 'Subscription count: [1-9]'; then
  echo "WARN: no subscriber on /cmd_vel yet (chassis may still be starting)"
fi

echo "Keyboard teleop (i/j/k/l). Ensure OLED Motor enable is ON."
echo "  speed=0.05 m/s  turn=0.15 rad/s"
echo "Press Ctrl+C to stop."
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.05 -p turn:=0.15
