#!/usr/bin/env bash
# 最终验收入口：SLAM 建图 + 双目标自主避障（bottle + 纸盒）+ VM RViz
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
CAMERA_SCRIPTS="/root/workspace/camera/scripts"
RVIZ_CFG="${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

print_guide() {
  cat <<EOF
================================================================================
  最终验收 — 建图 + 自主避障 + VM RViz（各终端独立运行，勿关窗口）
================================================================================

已执行: stop_car → wait USB → preflight
ROS_DOMAIN_ID=${ROS_DOMAIN_ID}   CHASSIS=${CHASSIS_PORT}   LIDAR=${LIDAR_PORT}

【重要】
  • 本模式用「视觉巡航」代替遥控扫图 — 勿同时开 run_teleop_calibrated.sh
  • T1 必须用 --no-tf（EKF 发布 odom_combined TF，供 SLAM）
  • 绕障需要 /scan — T2 雷达必须运行
  • 场地内放置 bottle / 纸盒，小车会自主前进、识别、绕障，同时 SLAM 建图

--------------------------------------------------------------------------------
  RDK 终端（按序启动，每步等上一步 OK 再开下一步）
--------------------------------------------------------------------------------

  [T1] 底盘 + URDF 静态 TF
       ${SCRIPT_DIR}/run_chassis.sh --no-tf
       等到: Gyro bias calibrated / /imu 有数据

  [T2] 官方 EKF（/odom + /imu → /odom_combined）
       ${SCRIPT_DIR}/run_odom_fusion_official.sh
       等到: 启动完成，停稳 5 s

  [T3] 雷达
       ${WS_YDLIDAR}/scripts/run_ydlidar_sdk.sh
       等到: /scan 有数据

  [T4] SLAM 建图（T1b 稳定 5 s 后再开；可选面壁验收见建图指南 §2.1）
       ${WS_YDLIDAR}/scripts/run_slam_on_car.sh

  [T5] 双目标自主避障（bottle + 纸盒，替代遥控）
       bash ${CAMERA_SCRIPTS}/run_vision_behavior_test.sh run-dual
       等到: warmup 完成 → 开始巡航检测

  ※ 不要开: run_teleop_calibrated.sh（与 T5 争抢 /cmd_vel）

--------------------------------------------------------------------------------
  RDK 验收检查（T4+T5 运行、小车慢走 1～2 m 后）
--------------------------------------------------------------------------------

       ${SCRIPT_DIR}/verify_final_acceptance.sh

       ${SCRIPT_DIR}/verify_rdk_map_publishing.sh

--------------------------------------------------------------------------------
  VM 终端（与 RDK 同一网段，ROS_DOMAIN_ID=0）
--------------------------------------------------------------------------------

       export ROS_DOMAIN_ID=0
       source /opt/ros/humble/setup.bash

       # 若已配置 vm_mapping:
       bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh

       # 或 RDK 拷贝配置:
       # scp ${RVIZ_CFG} user@VM_IP:~/Desktop/

       ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz
       # 或: ros2 run rviz2 rviz2 -d ~/Desktop/rdk_x5_slam_vm.rviz

  RViz 必设:
       Fixed Frame = map
       LaserScan   = /scan  (Reliability: Best Effort)
       Map         = /map

  通过标准:
       • 地图黑点随小车移动扩大（SLAM 建图）
       • 红点与黑墙重合
       • 遇 bottle → 转圈复检 → 绕障；遇纸盒 → 直接绕障
       • /vision_behavior/state 随行为变化

--------------------------------------------------------------------------------
  存图 / 停止
--------------------------------------------------------------------------------

       ${SCRIPT_DIR}/save_map_official.sh final_acceptance_$(date +%Y%m%d)
       ${SCRIPT_DIR}/stop_car.sh

  RViz 配置: ${RVIZ_CFG}

================================================================================
EOF
}

case "${1:-}" in
  -h|--help)
    echo "Usage: $0   — stop, preflight, print SLAM+vision+VM acceptance steps"
    exit 0
    ;;
esac

"${SCRIPT_DIR}/stop_car.sh"
"${SCRIPT_DIR}/wait_usb_ready.sh" 60
"${SCRIPT_DIR}/preflight_mapping.sh"
echo ""
print_guide
