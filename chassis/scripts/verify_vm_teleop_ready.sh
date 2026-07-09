#!/usr/bin/env bash
# Verify VM can teleop and monitor mapping (run on VM after RDK T1~T3 + T4a smoother).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/vm_mapping_env.sh"

PASS=0
FAIL=0

check() {
  local label="$1"
  local ok="$2"
  if [ "${ok}" = "1" ]; then
    echo "PASS: ${label}"
    PASS=$((PASS + 1))
  else
    echo "FAIL: ${label}"
    FAIL=$((FAIL + 1))
  fi
}

echo "=== VM teleop readiness (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}) ==="
echo ""

check "/scan has publisher (RDK lidar)" "$(topic_has_publisher /scan && echo 1 || echo 0)"
check "/odom has publisher (RDK chassis)" "$(topic_has_publisher /odom && echo 1 || echo 0)"
check "/map has publisher (RDK SLAM)" "$(topic_has_publisher /map && echo 1 || echo 0)"
check "/cmd_vel_teleop has subscriber (RDK smoother)" "$(topic_has_subscriber /cmd_vel_teleop && echo 1 || echo 0)"
check "/cmd_vel has subscriber (RDK chassis)" "$(topic_has_subscriber /cmd_vel && echo 1 || echo 0)"

echo ""
if [ "${FAIL}" -eq 0 ]; then
  echo "All checks passed. Start teleop:"
  echo "  ${SCRIPT_DIR}/run_teleop_mapping_vm.sh"
  exit 0
fi

echo "${FAIL} check(s) failed."
echo ""
echo "RDK side (SSH):"
echo "  T1: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
echo "  T1a-map: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh"
echo "  T1b-map: ${SCRIPT_DIR}/run_odom_fusion_mapped.sh"
echo "  T2: /root/workspace/ydlidar_ws/scripts/run_ydlidar_sdk.sh"
echo "  T3: /root/workspace/ydlidar_ws/scripts/run_slam_on_car.sh"
echo "  T4a: ${SCRIPT_DIR}/run_cmd_vel_smoother.sh"
echo ""
echo "VM side:"
echo "  export ROS_DOMAIN_ID=0 (same as RDK), bridged network"
exit 1
