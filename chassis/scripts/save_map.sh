#!/usr/bin/env bash
# Save SLAM map to /root/workspace/maps/<name> (requires T3 running).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP_NAME="${1:-my_room}"
OUT_DIR="/root/workspace/maps"
OUT_BASE="${OUT_DIR}/${MAP_NAME}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'async_slam_toolbox' >/dev/null && ! pgrep -f 'slam_toolbox' >/dev/null; then
  echo "ERROR: slam_toolbox not running."
  echo "  Start T3: /root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh"
  exit 1
fi

if ! timeout 8 ros2 topic echo /map --once 2>/dev/null | grep -q 'width:'; then
  echo "ERROR: /map has no data yet. Drive the robot to explore first."
  exit 1
fi

mkdir -p "${OUT_DIR}"
echo "Saving map to ${OUT_BASE}.pgm + ${OUT_BASE}.yaml ..."
ros2 run nav2_map_server map_saver_cli -f "${OUT_BASE}"

if [ -f "${OUT_BASE}.pgm" ] && [ -f "${OUT_BASE}.yaml" ]; then
  ls -lh "${OUT_BASE}.pgm" "${OUT_BASE}.yaml"
  echo "OK: map saved."
else
  echo "FAIL: map files not created."
  exit 1
fi
