#!/usr/bin/env bash
# Stage C: car-mounted SLAM with Wheeltec odometry + HDMI RViz.
set -eo pipefail

WS="/root/workspace/ydlidar_ws"
CHASSIS_WS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws"
MAP_WAIT_SEC=30
DEFAULT_MAP="/root/workspace/maps/my_room"

set +u
source /opt/tros/humble/setup.bash
if [ -f "${CHASSIS_WS}/install/setup.bash" ]; then
  source "${CHASSIS_WS}/install/setup.bash"
fi
set -u

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/var/run/lightdm/root/:0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"
export AMENT_PREFIX_PATH="${WS}/install/ydlidar_x3_bridge:${WS}/install/ydlidar_ros2_driver:${AMENT_PREFIX_PATH:-}"

print_usage() {
  cat <<EOF
阶段 C 车载建图（雷达固定在小车上）
  - 需先接好 /dev/wheeltec_controller 和 /dev/ydlidar
  - 灰白 Marker = 已探索区域  黑色 = 障碍  红色 = 实时扫描
  - 底盘发布 /odom，slam_toolbox 用里程计 + 雷达建图

遥控慢速扫图（另开终端）：
  source /opt/tros/humble/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
    --ros-args -p speed:=0.05 -p turn:=0.15

建图满意后保存：
  ros2 run nav2_map_server map_saver_cli -f ${DEFAULT_MAP}

检查地图探索进度：
  python3 ${WS}/scripts/check_map_status.py

停止全部：
  pkill -f rviz2; pkill -f map_to_markers; pkill -f async_slam_toolbox
  pkill -f wheeltec_c30d; pkill -f static_transform_publisher; pkill -f x3_scan_node.py
EOF
}

wait_for_topic() {
  local topic="$1"
  local label="$2"
  local i=0
  while [ "$i" -lt "$MAP_WAIT_SEC" ]; do
    if ros2 topic list 2>/dev/null | grep -qx "$topic"; then
      echo "OK: $label ($topic)"
      return 0
    fi
    sleep 1
    i=$((i + 1))
  done
  echo "WARN: 超时未看到 $topic"
  return 1
}

launch_laser_tf() {
  if ! pgrep -f 'child-frame-id laser_frame' >/dev/null; then
    echo "启动 TF: base_link -> laser_frame ..."
    ros2 run tf2_ros static_transform_publisher \
      --x 0 --y 0 --z 0.15 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id base_link --child-frame-id laser_frame &
    sleep 0.5
  fi
}

start_map_markers() {
  if ! pgrep -f 'map_to_markers.py' >/dev/null; then
    echo "启动地图 Marker 桥接 (/map -> /map_markers)..."
    python3 "${WS}/scripts/map_to_markers.py" &
    sleep 0.5
  fi
}

if [ ! -e /dev/wheeltec_controller ]; then
  echo "ERROR: /dev/wheeltec_controller 不存在，请先接好底盘 USB"
  exit 1
fi
if [ ! -e /dev/ydlidar ]; then
  echo "ERROR: /dev/ydlidar 不存在，请先接好雷达 USB"
  exit 1
fi

print_usage
echo "----------------------------------------"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "启动 Wheeltec 底盘 (发布 /odom + base_footprint TF)..."
  ros2 launch wheeltec_c30d_driver wheeltec_robot.launch.py &
  sleep 3
else
  echo "复用已在运行的底盘驱动"
fi

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null && ! pgrep -f 'x3_scan_node.py' >/dev/null; then
  echo "启动雷达 SDK 驱动 (ttyUSB0)..."
  "${WS}/scripts/run_ydlidar_sdk.sh" &
  sleep 3
else
  echo "复用已在运行的雷达"
fi

launch_laser_tf

if ! pgrep -f 'async_slam_toolbox' >/dev/null; then
  echo "启动 slam_toolbox (车载模式，使用 /odom)..."
  ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=false \
    slam_params_file:=${WS}/config/mapper_params_rdk.yaml &
  sleep 3
else
  echo "复用已在运行的 slam_toolbox"
fi

wait_for_topic "/odom" "底盘里程计"
wait_for_topic "/scan" "雷达扫描"
wait_for_topic "/map" "SLAM 地图"
start_map_markers

echo ""
python3 "${WS}/scripts/check_map_status.py" 5 || true
echo ""
echo "打开 RViz（Fixed Frame=map）..."
echo "关闭 RViz 后进程仍在后台，可用 teleop 慢速扫图。"
echo "----------------------------------------"

rviz2 -d "${WS}/config/slam_static.rviz"

echo ""
print_usage
