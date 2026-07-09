#!/usr/bin/env bash
# Run all automated lidar acceptance checks (layer help + distance + SLAM topics).
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

if ! pgrep -f x3_scan_node.py >/dev/null; then
  echo "ERROR: start lidar first: /root/workspace/ydlidar_ws/scripts/run_x3_lidar.sh"
  exit 1
fi

exec python3 /root/workspace/ydlidar_ws/scripts/verify_lidar_acceptance.py "$@"
