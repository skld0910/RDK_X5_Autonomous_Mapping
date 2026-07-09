#!/usr/bin/env bash
# Stage E: Nav2 autonomous navigation on saved map (Wheeltec + YDLIDAR X3).
set -eo pipefail

WS="/root/workspace/ydlidar_ws"
CHASSIS_WS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws"
MAP_FILE="${MAP:-/root/workspace/maps/test_map.yaml}"
NAV2_PARAMS="${WS}/config/nav2_params_rdk.yaml"
NAV2_RVIZ="/opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz"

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
Navigation2 自主导航（需已保存地图）
  地图: ${MAP_FILE}
  用法:
    MAP=/root/workspace/maps/my_room.yaml ${WS}/scripts/run_nav2_car.sh

RViz 操作:
  1. 点击 "2D Pose Estimate" 在地图上设置初始位置
  2. 点击 "2D Nav Goal" 设置目标点，小车将自动规划路径

另开终端遥控（可选）:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.05

停止:
  pkill -f rviz2; pkill -f nav2; pkill -f wheeltec_c30d; pkill -f ydlidar_ros2_driver_node
EOF
}

launch_laser_tf() {
  if ! pgrep -f 'child-frame-id laser_frame' >/dev/null; then
    ros2 run tf2_ros static_transform_publisher \
      --x 0 --y 0 --z 0.15 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id base_link --child-frame-id laser_frame &
    sleep 0.5
  fi
}

if [ ! -f "${MAP_FILE}" ]; then
  echo "ERROR: 地图文件不存在: ${MAP_FILE}"
  echo "请先建图并保存: ros2 run nav2_map_server map_saver_cli -f /root/workspace/maps/my_room"
  exit 1
fi
if [ ! -e /dev/wheeltec_controller ]; then
  echo "ERROR: /dev/wheeltec_controller 不存在"
  exit 1
fi
if [ ! -e /dev/ydlidar ]; then
  echo "ERROR: /dev/ydlidar 不存在"
  exit 1
fi

print_usage
echo "----------------------------------------"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "启动 Wheeltec 底盘..."
  ros2 launch wheeltec_c30d_driver wheeltec_robot.launch.py &
  sleep 3
fi

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "启动雷达 SDK 驱动..."
  "${WS}/scripts/run_ydlidar_sdk.sh" &
  sleep 2
fi

launch_laser_tf

echo "启动 Navigation2 (map_server + AMCL + planner)..."
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=false \
  map:="${MAP_FILE}" \
  params_file:="${NAV2_PARAMS}" \
  use_composition:=False &
NAV2_PID=$!
sleep 8

echo "打开 RViz Nav2 视图..."
if [ -f "${NAV2_RVIZ}" ]; then
  rviz2 -d "${NAV2_RVIZ}"
else
  rviz2
fi

kill "${NAV2_PID}" 2>/dev/null || true
echo ""
print_usage
