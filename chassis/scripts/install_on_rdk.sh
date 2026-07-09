#!/usr/bin/env bash
# One-shot setup on RDK X5: udev, pyserial, colcon build
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS="${PROJECT_DIR}/ros2_ws"

echo "=== WHEELTEC C30D motor test setup ==="

set +u
if [ -f /opt/tros/humble/setup.bash ]; then
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: ROS2 Humble not found. Source TROS/ROS first."
  exit 1
fi
set -u

echo "[1/5] Install pyserial if missing..."
python3 -c "import serial" 2>/dev/null || pip3 install --user pyserial

echo "[2/5] Install colcon if missing..."
if ! command -v colcon >/dev/null 2>&1; then
  sudo apt-get update -qq
  sudo apt-get install -y -qq python3-colcon-common-extensions
fi

echo "[3/5] Install udev rules..."
sudo cp "${PROJECT_DIR}/config/99-wheeltec-controller.rules" /etc/udev/rules.d/
sudo cp "${PROJECT_DIR}/config/99-ydlidar.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "      Re-plug USB cables for chassis and lidar now."

echo "[4/5] Add user to dialout (if needed)..."
sudo usermod -aG dialout "$(whoami)" 2>/dev/null || true

echo "[5/5] Build ROS2 workspace..."
cd "${WS}"
colcon build --symlink-install \
  --packages-select wheeltec_c30d_driver \
  --packages-ignore turn_on_wheeltec_robot wheeltec_robot_msg serial

echo ""
echo "Build complete. Add to ~/.bashrc:"
echo "  source ${WS}/install/setup.bash"
echo ""
echo "Next: bash scripts/run_chassis.sh"
