#!/usr/bin/env bash
# Stage 4 one-shot: lidar + laser odom + TF + slam_toolbox + RViz (HDMI desktop).
set -eo pipefail

WS="/root/workspace/ydlidar_ws"
MAP_WAIT_SEC=30
SLAM_PARAMS="${WS}/config/mapper_params_handheld.yaml"
RF2O_WS="${WS}/install/rf2o_laser_odometry"

set +u
source /opt/tros/humble/setup.bash
if [ -f "${RF2O_WS}/share/rf2o_laser_odometry/local_setup.bash" ]; then
  source "${RF2O_WS}/local_setup.bash"
fi
set -u

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/var/run/lightdm/root/:0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"

has_rf2o() {
  ros2 pkg prefix rf2o_laser_odometry >/dev/null 2>&1
}

launch_rf2o_odom() {
  if has_rf2o; then
    echo "启动 rf2o 激光里程计 (odom -> base_link)..."
    ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
      laser_scan_topic:=/scan &
    sleep 2
    return 0
  fi
  echo "WARN: rf2o_laser_odometry 未安装，回退静态 odom->base_link"
  echo "  安装: cd ${WS}/src && git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git"
  echo "        cd ${WS} && colcon build --packages-select rf2o_laser_odometry"
  ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id odom --child-frame-id base_link &
  sleep 0.5
  return 1
}

launch_tf_base_laser() {
  ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0.02 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id laser_frame &
}

start_map_markers() {
  if pgrep -f 'python3.*map_to_markers' >/dev/null; then
    echo "复用已在运行的 map_to_markers"
    return 0
  fi
  echo "启动地图 Marker 桥接 (/map -> /map_markers)..."
  python3 "${WS}/scripts/map_to_markers.py" &
  sleep 1
}

wait_for_map_markers() {
  local i=0
  echo "等待 /map_markers 首条消息..."
  while [ "$i" -lt "$MAP_WAIT_SEC" ]; do
    if timeout 5 ros2 topic echo /map_markers --once 2>/dev/null | grep -q 'frame_id:'; then
      echo "OK: /map_markers 已发布"
      return 0
    fi
    sleep 1
    i=$((i + 1))
  done
  echo "ERROR: /map_markers 未收到数据，请运行: ${WS}/scripts/diagnose_mapping.sh"
  return 1
}

print_usage() {
  cat <<EOF
阶段 4 建图（一键启动）
  - 浅蓝边界 = 地图范围 (map_boundary) — 启动后立即可见
  - 深灰点阵 = 尚未探索区域
  - 灰白 Marker = 已探索区域 (/map_markers)
  - 黑色 Marker = 障碍物/墙壁
  - 红色 LaserScan = 实时扫描

建图移动方式（重要）：
  - 沿墙缓慢平移，每走 0.3–0.5 m 停 2–3 秒
  - 约 70% 平移 + 30% 旋转，不要只举高或原地转圈
  - 雷达离地 30–50 cm，全程保持水平

诊断命令：
  ${WS}/scripts/diagnose_mapping.sh

备选 HDMI 地图窗口（无 RViz GLSL）：
  python3 ${WS}/scripts/map_preview_hdmi.py

建图满意后保存：
  source /opt/tros/humble/setup.bash
  ros2 run nav2_map_server map_saver_cli -f /root/workspace/maps/my_room

停止全部建图进程：
  pkill -f rviz2; pkill -f map_to_markers; pkill -f map_preview_hdmi
  pkill -f async_slam_toolbox; pkill -f rf2o_laser_odometry
  pkill -f 'static_transform_publisher'; pkill -f x3_scan_node.py
  sleep 2; pkill -9 -f x3_scan_node.py 2>/dev/null || true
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
  echo "WARN: 超时未看到 $topic，RViz 仍会继续打开"
  return 1
}

wait_for_scan_data() {
  local i=0
  echo "等待首帧 /scan 数据..."
  while [ "$i" -lt "$MAP_WAIT_SEC" ]; do
    if timeout 5 ros2 topic echo /scan --once 2>/dev/null | grep -q 'frame_id:'; then
      echo "OK: 首帧雷达扫描已收到"
      echo "等待 SLAM 处理首帧扫描..."
      sleep 5
      return 0
    fi
    sleep 1
    i=$((i + 1))
  done
  echo "WARN: 未收到 /scan 数据，RViz 仍会继续打开"
  return 1
}

ensure_static_tf() {
  if ! has_rf2o && ! pgrep -f 'child-frame-id base_link' >/dev/null; then
    echo "重启 TF: odom -> base_link (静态回退)"
    ros2 run tf2_ros static_transform_publisher \
      --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id odom --child-frame-id base_link &
    sleep 0.5
  fi
  if ! pgrep -f 'child-frame-id laser_frame' >/dev/null; then
    echo "重启 TF: base_link -> laser_frame"
    launch_tf_base_laser
    sleep 0.5
  fi
}

wait_for_tf() {
  ensure_static_tf
  echo "等待 map -> laser_frame TF ..."
  if python3 "${WS}/scripts/wait_for_map_tf.py" 30; then
    echo "OK: TF map -> laser_frame"
    return 0
  fi
  echo "WARN: TF map -> laser_frame 未就绪，RViz 仍会继续打开"
  return 1
}

if [ ! -e /dev/ydlidar ]; then
  echo "ERROR: /dev/ydlidar 不存在，请先接好雷达 USB"
  exit 1
fi

print_usage
echo "----------------------------------------"

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "启动雷达 SDK 驱动..."
  "${WS}/scripts/run_ydlidar_sdk.sh" &
  sleep 2
else
  echo "复用已在运行的雷达 SDK 驱动"
fi

if ! pgrep -f 'async_slam_toolbox' >/dev/null; then
  pkill -f 'static_transform_publisher' 2>/dev/null || true
  pkill -f 'rf2o_laser_odometry' 2>/dev/null || true
  sleep 1

  launch_rf2o_odom || true
  launch_tf_base_laser
  sleep 0.5

  echo "启动 slam_toolbox (手持模式)..."
  ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=false \
    slam_params_file:="${SLAM_PARAMS}" &
  sleep 3
else
  echo "复用已在运行的 slam_toolbox"
  ensure_static_tf
fi

wait_for_topic "/scan" "雷达扫描"
wait_for_scan_data
wait_for_topic "/map" "SLAM 地图"
wait_for_tf
start_map_markers
wait_for_map_markers || true

echo ""
python3 "${WS}/scripts/check_map_status.py" 5 || true
echo ""
echo "打开 RViz（Fixed Frame=map，应看到浅蓝地图边界 + 深灰未知区）..."
echo "关闭 RViz 窗口后，雷达与 SLAM 仍在后台运行，可继续走动建图。"
echo "----------------------------------------"

rviz2 -d "${WS}/config/slam_static.rviz"

echo ""
echo "RViz 已关闭。保存地图或停止进程："
print_usage
