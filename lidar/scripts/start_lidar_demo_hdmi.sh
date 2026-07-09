#!/usr/bin/env bash
# One-shot: TF + X3 bridge + RViz on HDMI (stage 1-3 demo)
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/var/run/lightdm/root/:0}"

pkill -f ydlidar_ros2_driver_node 2>/dev/null || true
sleep 1

/root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh &
sleep 2
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.02 --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_link --child-frame-id laser_frame &
sleep 1
/root/workspace/ydlidar_ws/scripts/run_rviz_lidar.sh
