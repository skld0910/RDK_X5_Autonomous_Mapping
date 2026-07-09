#!/usr/bin/env bash
# Stage 4 static SLAM: ensure lidar running, start TF + slam_toolbox (+ optional RViz)
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

if ! pgrep -f ydlidar_ros2_driver_node >/dev/null; then
  /root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh &
  sleep 2
fi

pkill -f 'static_transform_publisher' 2>/dev/null || true
sleep 1

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id odom --child-frame-id base_link &
sleep 0.5
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.02 --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_link --child-frame-id laser_frame &
sleep 0.5

echo "Starting slam_toolbox online_async (use_sim_time:=false)..."
exec ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:=/root/workspace/ydlidar_ws/config/mapper_params_rdk.yaml
