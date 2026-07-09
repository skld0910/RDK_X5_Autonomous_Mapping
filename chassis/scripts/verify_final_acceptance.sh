#!/usr/bin/env bash
# RDK 最终验收：建图栈 + 雷达 +（可选）双目标视觉是否就绪
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
FAIL=0

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
set +u
source /opt/tros/humble/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "========== 最终验收 — RDK 栈检查 =========="
echo ""

echo "--- 进程 ---"
check_proc() {
  local name="$1" pattern="$2" hint="$3" optional="${4:-}"
  if pgrep -f "${pattern}" >/dev/null 2>&1; then
    pass "${name} running"
  elif [ "${optional}" = "optional" ]; then
    warn "${name} not running yet — ${hint}"
  else
    fail "${name} not running — ${hint}"
  fi
}
check_proc "T1 底盘" "c30d_driver_node" "run_chassis.sh --no-tf"
check_proc "T1b EKF" "ekf_node|odom_imu_fusion" "run_odom_fusion_official.sh"
check_proc "T2 雷达" "ydlidar_ros2_driver_node" "run_ydlidar_sdk.sh"
check_proc "T3 SLAM" "async_slam_toolbox" "run_slam_on_car.sh"
check_proc "T5 视觉" "dual_vision_node|vision_behavior_node" "run_vision_behavior_test.sh run-dual" optional
echo ""

echo "--- 关键 topic ---"
for topic in /imu /odom /odom_combined /scan /map /cmd_vel; do
  if ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
    pass "${topic} publishing"
  else
    if [ "${topic}" = "/map" ]; then
      warn "${topic} no publisher — T3 SLAM 未起或尚未建图"
    elif [ "${topic}" = "/cmd_vel" ]; then
      warn "${topic} no publisher — T5 视觉未起或未巡航"
    else
      fail "${topic} no publisher"
    fi
  fi
done
echo ""

if pgrep -f 'dual_vision_node|vision_behavior_node' >/dev/null; then
  echo "--- 视觉行为 topic ---"
  for topic in /vision_behavior/state /vision_behavior/active /rect_detour/state; do
    if ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
      pass "${topic}"
    else
      warn "${topic} not publishing yet"
    fi
  done
  echo ""
fi

echo "--- 地图内容 ---"
if python3 "${WS_YDLIDAR}/scripts/check_map_status.py" 8 2>/dev/null; then
  pass "map has exploration data"
else
  warn "map empty — 让 T5 巡航慢走 30～60 s 后重跑"
  FAIL=1
fi
echo ""

echo "--- 冲突检查 ---"
if pgrep -f 'teleop|keyboard' >/dev/null && pgrep -f 'dual_vision_node|vision_behavior_node' >/dev/null; then
  fail "遥控与视觉同时运行 — 会争抢 /cmd_vel，请关 teleop"
  FAIL=1
else
  pass "无 teleop + 视觉冲突"
fi
if pgrep -f 'imu_yaw_mapper' >/dev/null; then
  fail "deprecated imu_yaw_mapper 在运行 — restart_mapped_orientation.sh"
  FAIL=1
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== RDK 最终验收栈 OK =========="
  echo "VM: bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh"
  echo "    ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz"
  exit 0
fi

echo "========== 需要修复后重跑 =========="
echo "  入口: ${SCRIPT_DIR}/start_final_acceptance.sh"
echo "  地图: ${SCRIPT_DIR}/verify_rdk_map_publishing.sh"
exit 1
