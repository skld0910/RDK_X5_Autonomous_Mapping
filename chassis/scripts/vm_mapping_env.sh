#!/usr/bin/env bash
# Minimal ROS2 env for VM (RViz + teleop). Source only; no serial/hardware deps.
# shellcheck disable=SC2034

VM_MAPPING_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
VM_MAPPING_PROJECT_DIR="$(cd "${VM_MAPPING_SCRIPT_DIR}/.." && pwd)"

set +u
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: ROS2 Humble not found on VM. Install: /opt/ros/humble/setup.bash" >&2
  return 1 2>/dev/null || exit 1
fi
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

topic_has_publisher() {
  local topic="$1"
  ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'
}

topic_has_subscriber() {
  local topic="$1"
  ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Subscription count: [1-9]'
}

wait_for_topic_publisher() {
  local topic="$1"
  local timeout_sec="${2:-15}"
  local i=0
  while [ "${i}" -lt "${timeout_sec}" ]; do
    if topic_has_publisher "${topic}"; then
      return 0
    fi
    sleep 1
    i=$((i + 1))
  done
  return 1
}
