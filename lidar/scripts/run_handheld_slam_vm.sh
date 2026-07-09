#!/usr/bin/env bash
# Handheld SLAM for VM visualization (no chassis /odom required).
# Use when chassis unavailable; move lidar slowly by hand.
set -eo pipefail

WS="/root/workspace/ydlidar_ws"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

set +u
source /opt/tros/humble/setup.bash
source "${WS}/install/setup.bash"
set -u

echo "=== Handheld SLAM (VM RViz path B) ==="
echo "  1. Keep run_ydlidar_sdk.sh running (ttyUSB0)"
echo "  2. VM: ros2 run rviz2 rviz2 -d ${WS}/config/rdk_x5_slam_vm.rviz"
echo "  3. Move lidar slowly; Fixed Frame=map"
echo "----------------------------------------"

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "Starting lidar..."
  "${WS}/scripts/run_ydlidar_sdk.sh" &
  sleep 3
fi

if ros2 pkg prefix rf2o_laser_odometry >/dev/null 2>&1; then
  if ! pgrep -f 'rf2o_laser_odometry' >/dev/null; then
    echo "Starting rf2o laser odometry..."
    ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py laser_scan_topic:=/scan &
    sleep 2
  fi
else
  echo "WARN: rf2o not built; using static odom->base_link"
  if ! pgrep -f 'child-frame-id base_link' >/dev/null; then
    ros2 run tf2_ros static_transform_publisher \
      --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id odom --child-frame-id base_link &
    sleep 0.5
  fi
fi

if ! pgrep -f 'child-frame-id laser_frame' >/dev/null; then
  ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0.02 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id laser_frame &
  sleep 0.5
fi

if ! pgrep -f 'map_to_markers.py' >/dev/null; then
  python3 "${WS}/scripts/map_to_markers.py" &
  sleep 0.5
fi

exec ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:=${WS}/config/mapper_params_handheld.yaml
