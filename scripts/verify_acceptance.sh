#!/usr/bin/env bash
# 整合工程 — RDK 最终验收栈检查
set -eo pipefail

# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"

FAIL=0
pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

echo "========== 整合工程验收 — RDK 栈检查 =========="
echo "  ROOT=${RDK_AM_ROOT}"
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
check_proc "T5 视觉" "dual_vision_node|vision_behavior_node" "run-dual" optional
echo ""

echo "--- 关键 topic ---"
for topic in /imu /odom /odom_combined /scan /map /cmd_vel; do
  if ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
    pass "${topic} publishing"
  else
    case "${topic}" in
      /map) warn "${topic} no publisher — T3 未起或尚未建图" ;;
      /cmd_vel) warn "${topic} no publisher — T5 未起" ;;
      *) fail "${topic} no publisher" ;;
    esac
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
if python3 "${LIDAR_SCRIPTS}/check_map_status.py" 8 2>/dev/null; then
  pass "map has exploration data"
else
  warn "map empty — T5 巡航 30～60 s 后重跑"
  FAIL=1
fi
echo ""

echo "--- 冲突检查 ---"
if pgrep -f 'teleop|keyboard' >/dev/null && pgrep -f 'dual_vision_node|vision_behavior_node' >/dev/null; then
  fail "遥控与视觉同时运行 — 会争抢 /cmd_vel"
  FAIL=1
else
  pass "无 teleop + 视觉冲突"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== RDK 验收栈 OK =========="
  exit 0
fi
echo "========== 需要修复后重跑 =========="
echo "  入口: ${RDK_AM_SCRIPTS}/start_acceptance.sh"
exit 1
