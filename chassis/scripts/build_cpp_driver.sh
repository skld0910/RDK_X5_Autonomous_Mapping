#!/usr/bin/env bash
# Optional: build C++ turn_on_wheeltec_robot (needs ackermann_msgs on RDK)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS="${PROJECT_DIR}/ros2_ws"

if [ -f /opt/tros/humble/setup.bash ]; then
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi

echo "Installing ackermann_msgs if available..."
sudo apt-get update -qq
sudo apt-get install -y ros-humble-ackermann-msgs 2>/dev/null || \
  echo "WARN: ackermann_msgs not in apt; C++ build may fail."

cd "${WS}"
colcon build --symlink-install \
  --packages-select serial wheeltec_robot_msg turn_on_wheeltec_robot

echo "C++ build done. Launch with:"
echo "  ros2 launch turn_on_wheeltec_robot wheeltec_robot_minimal.launch.py"
