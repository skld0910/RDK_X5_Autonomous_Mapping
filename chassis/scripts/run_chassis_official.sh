#!/usr/bin/env bash
# 官方底盘启动 — 发布 /odom 和 IMU，TF 交给 EKF（odom_combined->base_footprint）
# 对齐 turn_on_wheeltec_robot.launch.py 中的底盘部分
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common_env.sh"

echo "[官方底盘] publish_tf=false, /odom 供 EKF 订阅"
exec ros2 launch wheeltec_c30d_driver wheeltec_robot.launch.py publish_tf:=false
