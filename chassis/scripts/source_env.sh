#!/usr/bin/env bash
# Shared ROS2 + workspace environment for motor test scripts
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS="${PROJECT_DIR}/ros2_ws"

set +u
if [ -f /opt/tros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
set -u

if [ -f "${WS}/install/setup.bash" ]; then
  set +u
  # shellcheck disable=SC1091
  source "${WS}/install/setup.bash"
  set -u
  export AMENT_PREFIX_PATH="${WS}/install/wheeltec_c30d_driver:${AMENT_PREFIX_PATH:-}"
fi
