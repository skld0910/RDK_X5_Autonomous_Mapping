#!/usr/bin/env bash
# Official mapping entry: stop old nodes, wait USB, preflight, print T1~T7 commands.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

print_guide() {
  cat <<EOF
=== 轮趣官方建图流程（workplace_qing 对齐）===

已执行: stop_car → wait USB → preflight
Ports: CHASSIS=${CHASSIS_PORT}  LIDAR=${LIDAR_PORT}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID}

--- 各开一终端，按序启动（路径可直接复制）---

T1  底盘（必须 publish_tf=false，URDF 含 laser/gyro 静态 TF）:
  ${SCRIPT_DIR}/run_chassis.sh --no-tf

T1b  官方 EKF（/odom + /imu -> /odom_combined）:
  ${SCRIPT_DIR}/run_odom_fusion_official.sh

  已废弃: run_imu_yaw_mapper.sh / run_odom_fusion_mapped.sh

T2  雷达:
  ${SCRIPT_DIR}/run_ydlidar.sh

  激光 TF 来自 URDF（勿单独 run_static_tf_laser.sh）

T3  SLAM:
  ${SCRIPT_DIR}/run_slam_official.sh
  或: /root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh

T4  遥控（建图）:
  ${SCRIPT_DIR}/run_teleop_calibrated.sh

--- 扫图前验收（车对墙）---
  ${SCRIPT_DIR}/verify_wall_scan_alignment.sh
  ${SCRIPT_DIR}/verify_default_orientation.sh
  ${SCRIPT_DIR}/verify_official_alignment.sh

--- topic 检查 ---
ros2 topic hz /odom
ros2 topic hz /imu
ros2 topic hz /odom_combined
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo base_footprint laser

存图（T3 不要关）:
  ${SCRIPT_DIR}/save_map_official.sh my_room_official

EOF
}

case "${1:-}" in
  -h|--help)
    echo "Usage: $0   — stop, preflight, print official mapping steps"
    exit 0
    ;;
esac

"${SCRIPT_DIR}/stop_car.sh"
"${SCRIPT_DIR}/wait_usb_ready.sh" 60
"${SCRIPT_DIR}/preflight_mapping.sh"
echo ""
print_guide
