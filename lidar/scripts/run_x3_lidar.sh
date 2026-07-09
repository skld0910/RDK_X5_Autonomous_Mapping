#!/usr/bin/env bash
set -eo pipefail

echo "DEPRECATED: run_x3_lidar.sh parses raw serial as LaserScan and is wrong for this car."
echo "  Use: /root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh"
echo "  Or:  /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_car_mapping.sh"
sleep 2

WS="/root/workspace/ydlidar_ws"
set +u
source /opt/tros/humble/setup.bash
set -u
export AMENT_PREFIX_PATH="${WS}/install/ydlidar_x3_bridge:${WS}/install/ydlidar_ros2_driver:${AMENT_PREFIX_PATH:-}"
export PYTHONPATH="${WS}/install/ydlidar_x3_bridge/lib/python3.10/site-packages:${PYTHONPATH:-}"

if pgrep -f 'x3_scan_node.py' >/dev/null; then
  echo "ERROR: 雷达桥接已在运行，不要重复启动。"
  echo "  查看: pgrep -af x3_scan_node"
  echo "  停止: pkill -f x3_scan_node.py"
  exit 1
fi

exec python3 "${WS}/src/ydlidar_x3_bridge/ydlidar_x3_bridge/x3_scan_node.py" "$@"
