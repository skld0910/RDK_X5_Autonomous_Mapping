#!/usr/bin/env bash
# Wait until udev symlinks exist and serial ports are free (after power-on).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TIMEOUT="${1:-60}"
CHASSIS="/dev/wheeltec_controller"
LIDAR="/dev/ydlidar"

port_status() {
  local dev="$1"
  if [ ! -e "${dev}" ]; then
    echo "missing"
  elif fuser "${dev}" >/dev/null 2>&1; then
    echo "busy"
  else
    echo "free"
  fi
}

echo "=== Waiting for USB devices (max ${TIMEOUT}s) ==="

for i in $(seq 1 "${TIMEOUT}"); do
  chassis_ok=0
  lidar_ok=0

  if [ -e "${CHASSIS}" ] && ! fuser "${CHASSIS}" >/dev/null 2>&1; then
    chassis_ok=1
  fi
  if [ -e "${LIDAR}" ] && ! fuser "${LIDAR}" >/dev/null 2>&1; then
    lidar_ok=1
  fi

  if [ "${chassis_ok}" -eq 1 ] && [ "${lidar_ok}" -eq 1 ]; then
    echo "OK: ${CHASSIS} and ${LIDAR} ready (${i}s)"
    ls -l "${CHASSIS}" "${LIDAR}"
    exit 0
  fi

  if [ $((i % 5)) -eq 0 ]; then
    echo "  waiting ... (${i}/${TIMEOUT}s) chassis=$(port_status "${CHASSIS}") lidar=$(port_status "${LIDAR}")"
  fi
  sleep 1
done

echo "ERROR: USB devices not ready after ${TIMEOUT}s."
echo ""
echo "Device status:"
echo "  chassis=$(port_status "${CHASSIS}")  lidar=$(port_status "${LIDAR}")"
ls -l /dev/ttyACM* /dev/ttyUSB* /dev/wheeltec_controller /dev/ydlidar 2>/dev/null || true
echo ""
echo "Processes holding serial ports:"
fuser -v /dev/ttyACM0 /dev/ttyUSB0 "${CHASSIS}" "${LIDAR}" 2>&1 || true
echo ""
echo "Fix:"
echo "  ${SCRIPT_DIR}/stop_car.sh"
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo "  sudo systemctl stop ModemManager   # ModemManager is running and may hold ttyACM0"
fi
echo "  ${SCRIPT_DIR}/install_mapping_boot.sh   # re-install udev (ID_MM_DEVICE_IGNORE)"
echo "  ${SCRIPT_DIR}/detect_usb_ports.sh       # if symlinks missing"
exit 1
