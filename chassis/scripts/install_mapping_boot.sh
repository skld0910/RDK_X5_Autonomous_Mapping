#!/usr/bin/env bash
# One-time: udev rules + fixed car_ports.env for stable mapping after reboot.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS="${PROJECT_DIR}/ros2_ws"
CAR_PORTS_ENV="/root/workspace/config/car_ports.env"
YDLIDAR_WS="/root/workspace/ydlidar_ws"

echo "=== Mapping boot setup (one-time) ==="

set +u
if [ -f /opt/tros/humble/setup.bash ]; then
  source /opt/tros/humble/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: ROS2 Humble not found."
  exit 1
fi

echo "[1/6] Install pyserial if missing..."
python3 -c "import serial" 2>/dev/null || pip3 install --user pyserial

echo "[2/6] Install udev rules..."
sudo cp "${PROJECT_DIR}/config/99-wheeltec-controller.rules" /etc/udev/rules.d/
sudo cp "${PROJECT_DIR}/config/99-ydlidar.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "      Re-plug USB cables for chassis and lidar if symlinks are missing."
echo "      Rules include ID_MM_DEVICE_IGNORE (ModemManager won't grab ttyACM0)."
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo "      ModemManager is running — stop once or re-plug USB after udev reload:"
  echo "        sudo systemctl stop ModemManager"
fi

echo "[3/6] Add user to dialout..."
sudo usermod -aG dialout "$(whoami)" 2>/dev/null || true

echo "[4/6] Write fixed car_ports.env (udev symlinks)..."
mkdir -p "$(dirname "${CAR_PORTS_ENV}")"
cat >"${CAR_PORTS_ENV}" <<'EOF'
CHASSIS_PORT=/dev/wheeltec_controller
LIDAR_PORT=/dev/ydlidar
EOF
echo "      Wrote ${CAR_PORTS_ENV}"

echo "[5/6] Build workspaces if needed..."
if [ -f "${WS}/install/setup.bash" ]; then
  echo "      wheeltec workspace: OK"
else
  cd "${WS}"
  colcon build --symlink-install \
    --packages-select wheeltec_c30d_driver \
    --packages-ignore turn_on_wheeltec_robot wheeltec_robot_msg serial
fi

if [ -f "${YDLIDAR_WS}/install/setup.bash" ]; then
  echo "      ydlidar workspace: OK"
else
  echo "      WARN: build ydlidar_ws manually if lidar driver missing"
fi

echo "[6/6] ROS_DOMAIN_ID in ~/.bashrc..."
BASHRC="${HOME}/.bashrc"
if ! grep -q 'ROS_DOMAIN_ID=0' "${BASHRC}" 2>/dev/null; then
  cat >>"${BASHRC}" <<'EOF'

# Car SLAM + VM RViz (same DDS domain)
export ROS_DOMAIN_ID=0
EOF
  echo "      Added export ROS_DOMAIN_ID=0 to ${BASHRC}"
else
  echo "      ROS_DOMAIN_ID already in ${BASHRC}"
fi

echo ""
echo "=== Verify udev symlinks ==="
sleep 2
ls -l /dev/wheeltec_controller /dev/ydlidar 2>/dev/null || {
  echo "WARN: symlinks not found yet. Re-plug USB, then run:"
  echo "  ls -l /dev/wheeltec_controller /dev/ydlidar"
  echo "  Or fallback: ${SCRIPT_DIR}/detect_usb_ports.sh"
}

echo ""
echo "Done. Daily mapping entry point:"
echo "  ${SCRIPT_DIR}/start_mapping.sh"
