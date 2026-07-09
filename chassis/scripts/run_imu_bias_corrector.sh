#!/usr/bin/env bash
# T1a: IMU bias correction + ZARU — start before T1b EKF fusion.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running."
  echo "  Start T1 with: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if pgrep -f 'imu_bias_corrector.py' >/dev/null; then
  echo "ERROR: imu_bias_corrector already running."
  exit 1
fi

echo "Starting IMU bias corrector (imu -> imu_corrected, ZARU when stationary)..."
echo "  Keep robot still ~3s for initial gyro bias calibration."
exec python3 "${SCRIPT_DIR}/imu_bias_corrector.py"
