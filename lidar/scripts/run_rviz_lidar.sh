#!/usr/bin/env bash
# Stage 3: open RViz2 on HDMI desktop for YDLIDAR X3 /scan visualization.
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/var/run/lightdm/root/:0}"

echo "RViz 阶段 3: 红色=LaserScan(/scan), Fixed Frame=laser_frame"
echo "  举高/原地转圈时弧线几乎不变是正常的（相对雷达坐标）"
echo "  手挡测试: 手掌靠近应看到距离变短"

RVIZ_CONFIG="/root/workspace/ydlidar_ws/src/ydlidar_ros2_driver/config/ydlidar.rviz"
exec rviz2 -d "${RVIZ_CONFIG}"
