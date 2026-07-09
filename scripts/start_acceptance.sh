#!/usr/bin/env bash
# =============================================================================
# start_acceptance.sh — 整合工程验收入口（打印 T1~T5 + VM 全流程）
#
# 执行顺序：stop_all → wait_usb → preflight_mapping → 打印操作指南
# 不自动启动各终端，需人工按指南分终端运行
# =============================================================================
set -eo pipefail

# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"

RVIZ_CFG="${RDK_AM_LIDAR}/config/rdk_x5_slam_vm.rviz"

print_guide() {
  cat <<EOF
================================================================================
  RDK X5 自主建图验收 — SLAM + 双目标避障 + VM RViz
  工程根目录: ${RDK_AM_ROOT}
================================================================================

已执行: stop_all → wait USB → preflight
ROS_DOMAIN_ID=${ROS_DOMAIN_ID}   CHASSIS=${CHASSIS_PORT}   LIDAR=${LIDAR_PORT}

【重要】
  • 视觉巡航代替遥控扫图 — 勿同时开 run_teleop_calibrated.sh
  • T1 必须用 --no-tf
  • 绕障需要 /scan — T2 雷达必须运行

--------------------------------------------------------------------------------
  RDK 终端（按序启动）
--------------------------------------------------------------------------------

  [T1] 底盘 + URDF 静态 TF
       ${MOTOR_SCRIPTS}/run_chassis.sh --no-tf

  [T2] 官方 EKF
       ${MOTOR_SCRIPTS}/run_odom_fusion_official.sh

  [T3] 雷达
       ${LIDAR_SCRIPTS}/run_ydlidar_sdk.sh

  [T4] SLAM 建图
       ${LIDAR_SCRIPTS}/run_slam_on_car.sh

  [T5] 双目标自主避障（bottle + 纸盒）
       bash ${RDK_AM_VISION}/scripts/run_vision_behavior_test.sh run-dual

--------------------------------------------------------------------------------
  验收检查
--------------------------------------------------------------------------------

       ${RDK_AM_SCRIPTS}/verify_acceptance.sh
       ${MOTOR_SCRIPTS}/verify_rdk_map_publishing.sh

--------------------------------------------------------------------------------
  VM RViz（ROS_DOMAIN_ID=0，与 RDK 同网段）
--------------------------------------------------------------------------------

       bash ${RDK_AM_SCRIPTS}/pack_vm_client.sh /tmp/vm_teleop_client.tgz
       # 拷到 VM 后:
       bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
       ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz

  Fixed Frame=map   LaserScan=/scan (Best Effort)   Map=/map

--------------------------------------------------------------------------------
  存图 / 停止
--------------------------------------------------------------------------------

       ${MOTOR_SCRIPTS}/save_map_official.sh final_acceptance_\$(date +%Y%m%d)
       ${RDK_AM_SCRIPTS}/stop_all.sh

  详细手册: ${RDK_AM_ROOT}/docs/RDK建图终端操作指南.md
  RViz 配置: ${RVIZ_CFG}

================================================================================
EOF
}

case "${1:-}" in
  -h|--help)
    echo "Usage: $0   — stop, preflight, print acceptance steps"
    exit 0
    ;;
esac

"${RDK_AM_SCRIPTS}/stop_all.sh"
"${MOTOR_SCRIPTS}/wait_usb_ready.sh" 60
"${MOTOR_SCRIPTS}/preflight_mapping.sh"
echo ""
print_guide
