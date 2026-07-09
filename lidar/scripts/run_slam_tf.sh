#!/usr/bin/env bash
# Static SLAM TF: odom->base_link and base_link->laser_frame
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id odom --child-frame-id base_link &
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.02 --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_link --child-frame-id laser_frame
