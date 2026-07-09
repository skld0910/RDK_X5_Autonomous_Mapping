#!/usr/bin/env bash
# In-place turn slip test: compare /odom yaw vs IMU-integrated yaw (requires T1).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WZ="${1:-0.08}"
DURATION="${2:-3.0}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running. Start T1: ${SCRIPT_DIR}/run_chassis.sh"
  exit 1
fi

echo "=== Turn slip test (wheels off ground OR clear area) ==="
echo "  Rotating in place: angular.z=${WZ} for ${DURATION}s"
echo "  Ensure space is clear. Ctrl+C to abort."
sleep 2

python3 "${SCRIPT_DIR}/check_odom_turn.py" "${WZ}" "${DURATION}"
