#!/usr/bin/env bash
# VM mapping teleop via ROS teleop_twist_keyboard (no workspace copy required).
# Publishes to /cmd_vel_teleop -> RDK cmd_vel_smoother -> /cmd_vel
#
# Copy this single file to VM, e.g. ~/Desktop/run_teleop_vm_keyboard.sh
#   bash ~/Desktop/run_teleop_vm_keyboard.sh
#
# Requires on RDK: T1~T3 + run_cmd_vel_smoother.sh (T4a)
set -eo pipefail

TELEOP_SPEED="${TELEOP_SPEED:-0.08}"
TELEOP_TURN="${TELEOP_TURN:-0.22}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

set +u
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
elif [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
else
  echo "ERROR: ROS2 Humble not found (/opt/ros/humble or /opt/tros/humble)" >&2
  exit 1
fi
set -u

if ! ros2 pkg list 2>/dev/null | grep -q teleop_twist_keyboard; then
  echo "ERROR: teleop_twist_keyboard not installed on VM."
  echo "  sudo apt install ros-humble-teleop-twist-keyboard"
  exit 1
fi

echo "=== VM keyboard teleop (teleop_twist_keyboard -> /cmd_vel_teleop) ==="
echo "  Checking RDK smoother subscriber on /cmd_vel_teleop..."

if ! ros2 topic info /cmd_vel_teleop 2>/dev/null | grep -qE 'Subscription count: [1-9]'; then
  echo "ERROR: /cmd_vel_teleop has no subscriber."
  echo "  On RDK run: run_cmd_vel_smoother.sh (T4a)"
  echo "  Check ROS_DOMAIN_ID=0 and VM/RDK on same network."
  exit 1
fi
echo "OK: RDK smoother ready"

if ros2 topic info /scan 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
  echo "OK: /scan visible from RDK"
else
  echo "WARN: /scan not visible — RDK lidar/SLAM may not be running"
fi

cat <<EOF

  speed=${TELEOP_SPEED} m/s  turn=${TELEOP_TURN} rad/s
  pipeline: VM keyboard -> /cmd_vel_teleop -> RDK smoother -> /cmd_vel

  Click THIS terminal before keys. i/j/k/l  k=stop
  Override: TELEOP_SPEED=0.08 TELEOP_TURN=0.22 $0
  Ensure RDK OLED Motor enable is ON. Ctrl+C to stop.

EOF

exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p "speed:=${TELEOP_SPEED}" \
  -p "turn:=${TELEOP_TURN}" \
  --remap cmd_vel:=cmd_vel_teleop
