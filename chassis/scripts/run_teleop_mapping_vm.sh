#!/usr/bin/env bash
# VM mapping teleop: latch keyboard publishes /cmd_vel_teleop over ROS2 DDS.
# Requires RDK: T1~T3 + run_cmd_vel_smoother.sh (T4a).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/vm_mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults

echo "=== VM mapping latch teleop ==="
echo "  Checking ROS network (RDK must be running T1~T3 + smoother)..."
echo ""

if ! wait_for_topic_publisher /scan 10; then
  echo "ERROR: /scan has no publisher."
  echo "  Start RDK: T2 lidar + T3 SLAM stack. Check ROS_DOMAIN_ID=0 and network."
  exit 1
fi
echo "OK: /scan publishing"

if ! topic_has_subscriber /cmd_vel_teleop; then
  echo "ERROR: /cmd_vel_teleop has no subscriber (cmd_vel smoother not running on RDK)."
  echo "  On RDK run: ${SCRIPT_DIR}/run_cmd_vel_smoother.sh"
  echo "  Or: ${SCRIPT_DIR}/verify_vm_teleop_ready.sh"
  exit 1
fi
echo "OK: /cmd_vel_teleop has subscriber (RDK smoother ready)"

cat <<EOF

  teleop speed=${TELEOP_SPEED} m/s  turn=${TELEOP_TURN} rad/s
  pipeline: VM keyboard -> /cmd_vel_teleop -> RDK smoother -> /cmd_vel -> chassis

Driving tips:
  1. Click THIS terminal window before pressing keys (not RDK SSH)
  2. Press j/l ONCE to latch turn; press k to stop
  3. Prefer arc turns: u/o while moving forward
  4. Default speeds tuned for SLAM — do not raise without retuning

Override: TELEOP_SPEED=0.08 TELEOP_TURN=0.22 $0
Ensure RDK OLED Motor enable is ON. Ctrl+C to stop.
EOF

exec python3 "${SCRIPT_DIR}/mapping_teleop_latch.py" \
  --ros-args \
  -p "linear_speed:=${TELEOP_SPEED}" \
  -p "angular_speed:=${TELEOP_TURN}"
