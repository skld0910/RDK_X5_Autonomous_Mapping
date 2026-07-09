#!/usr/bin/env bash
# Restart T3 SLAM only for a fresh map after URDF / EKF alignment is confirmed.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: T1 not running."
  exit 1
fi
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: deprecated imu_yaw_mapper running. Run: ${SCRIPT_DIR}/restart_mapped_orientation.sh"
  exit 1
fi
if ! pgrep -f 'ekf_node' >/dev/null; then
  echo "ERROR: T1b EKF not running. Run: ${SCRIPT_DIR}/run_odom_fusion_official.sh --detach"
  exit 1
fi

echo "=== Prepare fresh map scan (restart T3 only) ==="
echo "Prerequisites:"
echo "  1) ${SCRIPT_DIR}/verify_wall_scan_alignment.sh  (car facing wall)"
echo "  2) ${SCRIPT_DIR}/verify_default_orientation.sh"
echo ""

pkill -f 'slam_toolbox' 2>/dev/null || true
pkill -f 'online_async_launch.py' 2>/dev/null || true
pkill -f 'map_to_markers.py' 2>/dev/null || true
sleep 1

if pgrep -f 'slam_toolbox' >/dev/null; then
  pkill -9 -f 'slam_toolbox' 2>/dev/null || true
  sleep 0.5
fi

echo "Starting T3 SLAM (new map session)..."
echo "  /root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh"
echo ""
echo "VM RViz: Fixed Frame = map"
echo "  Red scan dots should overlap black map walls when driving slowly"
echo "  Teleop: ${SCRIPT_DIR}/run_teleop_calibrated.sh"
echo ""
echo "If map orientation wrong: tune URDF laser_joint (not reversion:true — use roll pi in URDF)"
