#!/usr/bin/env bash
# One-shot diagnostic for handheld / car SLAM mapping pipeline.
set -eo pipefail

WS="/root/workspace/ydlidar_ws"

set +u
source /opt/tros/humble/setup.bash
set -u

echo "========== 建图诊断 =========="
echo ""

echo "--- 进程 ---"
pgrep -af 'c30d_driver_node|ydlidar_ros2_driver_node|map_to_markers|async_slam_toolbox|x3_scan_node|rf2o|static_transform_publisher' 2>/dev/null || echo "(无相关进程)"
echo ""

echo "--- 话题 ---"
for topic in /scan /map /map_markers /odom; do
  if ros2 topic list 2>/dev/null | grep -qx "$topic"; then
    if ros2 topic info "$topic" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
      echo "OK: $topic (publishing)"
    else
      echo "WARN: $topic (listed but no publisher)"
    fi
  else
    echo "MISSING: $topic"
  fi
done
echo ""

echo "--- TF (car mode) ---"
if python3 "${WS}/scripts/wait_for_map_tf.py" 5; then
  echo "OK: map -> laser_frame"
else
  echo "FAIL: map -> laser_frame (check odom + base_footprint + base_link + laser_frame)"
fi
if timeout 4 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -q 'Translation:'; then
  echo "OK: odom -> base_footprint"
else
  echo "WARN: odom -> base_footprint not available (start run_chassis.sh)"
fi
echo ""

echo "--- /scan 有效点数 (应 >> 2) ---"
python3 <<'PY'
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node('scan_diag')
msg = None

def cb(m):
    global msg
    msg = m

node.create_subscription(LaserScan, '/scan', cb, 10)
for _ in range(30):
    rclpy.spin_once(node, timeout_sec=0.2)
    if msg:
        break

if not msg:
    print('FAIL: 未收到 /scan')
else:
    valid = sum(1 for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max)
    print(f'frame_id={msg.header.frame_id}  valid_points={valid}  total_bins={len(msg.ranges)}')
    if valid < 10:
        print('WARN: 扫描点过少，SLAM 难以建图。请对墙测试或检查 /dev/ydlidar')
node.destroy_node()
rclpy.shutdown()
PY
echo ""

echo "--- 话题频率 (5s) ---"
for topic in /odom /scan /map /map_markers; do
  echo -n "$topic: "
  timeout 6 ros2 topic hz "$topic" 2>&1 | head -1 || echo "无数据"
done
echo ""

echo "--- 地图探索状态 ---"
python3 "${WS}/scripts/check_map_status.py" 5 || true
echo ""
echo "车载一键重启: /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/run_car_mapping.sh"
echo "车载验收:     /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/verify_car_slam.sh"
echo "手持完整重启: pkill -f rviz2; pkill -f map_to_markers; pkill -f async_slam; pkill -f x3_scan; pkill -f rf2o; pkill -f static_transform; sleep 3; ${WS}/scripts/run_mapping_hdmi.sh"
