#!/usr/bin/env bash
# Source detected chassis/lidar serial ports. Prefer udev symlinks when present.
CAR_PORTS_ENV="${CAR_PORTS_ENV:-/root/workspace/config/car_ports.env}"

if [ -e /dev/wheeltec_controller ]; then
  CHASSIS_PORT="/dev/wheeltec_controller"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  CHASSIS_PORT="${CHASSIS_PORT:-/dev/ttyACM0}"
fi

if [ -e /dev/ydlidar ]; then
  LIDAR_PORT="/dev/ydlidar"
elif [ -f "${CAR_PORTS_ENV}" ]; then
  # shellcheck disable=SC1090
  set -a
  source "${CAR_PORTS_ENV}"
  set +a
else
  LIDAR_PORT="${LIDAR_PORT:-/dev/ttyUSB0}"
fi

export CHASSIS_PORT LIDAR_PORT

preflight_serial_port() {
  local port="$1"
  local label="$2"

  if [ ! -e "${port}" ]; then
    echo "ERROR: ${label} port ${port} does not exist."
    echo "  Re-plug USB cables, then run:"
    echo "    /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh"
    echo "    /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/detect_usb_ports.sh"
    return 1
  fi

  if fuser "${port}" >/dev/null 2>&1; then
    echo "ERROR: ${label} port ${port} is busy."
    echo "  Run: /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh"
    return 1
  fi
  return 0
}

require_car_ports_env() {
  if [ ! -f "${CAR_PORTS_ENV}" ]; then
    echo "ERROR: ${CAR_PORTS_ENV} not found."
    echo "  Run: /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/detect_usb_ports.sh"
    return 1
  fi
  return 0
}
