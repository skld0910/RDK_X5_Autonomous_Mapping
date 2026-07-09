#!/usr/bin/env bash
# A/B compare turn smoothness at multiple angular speeds + post-turn stationary drift.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

SPEEDS="${*:-0.22 0.30 0.35}"
TURN_SEC="${TURN_SEC:-5}"
DRIFT_SEC="${DRIFT_SEC:-15}"
DRIFT_MAX_DEG="${DRIFT_MAX_DEG:-0.5}"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: T1 chassis not running."
  echo "  Start: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

echo "=== Turn speed A/B (speeds: ${SPEEDS}) ==="
echo "Requires clear floor. T1a-map + T1b-map recommended for drift test."
echo ""

FAIL=0
for wz in ${SPEEDS}; do
  echo "----------------------------------------"
  echo "Turn test wz=${wz} rad/s for ${TURN_SEC}s"
  echo "----------------------------------------"
  if ! "${SCRIPT_DIR}/test_smooth_turn.sh" "${wz}" "${TURN_SEC}"; then
    echo "WARN: test_smooth_turn failed at wz=${wz}"
  fi
  echo ""
  echo "Stopping after turn..."
  ros2 topic pub /cmd_vel_teleop geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once 2>/dev/null || \
  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once 2>/dev/null || true
  sleep 2
  if pgrep -f 'ekf_node' >/dev/null || pgrep -f 'odom_imu_fusion.py' >/dev/null; then
    echo "Post-turn stationary drift (${DRIFT_SEC}s, max ${DRIFT_MAX_DEG} deg)..."
    if "${SCRIPT_DIR}/verify_stationary_yaw_drift.sh" "${DRIFT_SEC}" "${DRIFT_MAX_DEG}"; then
      echo "OK: post-turn drift PASS at wz=${wz}"
    else
      echo "FAIL: post-turn drift at wz=${wz}"
      FAIL=1
    fi
  else
    echo "SKIP: T1b-map not running — start run_imu_yaw_mapper.sh + run_odom_fusion_mapped.sh"
  fi
  echo ""
  sleep 1
done

echo "=== Summary ==="
echo "  Compare STUTTER vs continuous rotation above."
echo "  If 0.22 STUTTER and 0.35 smooth -> use mapping_motion_profile_fast.yaml"
echo "  If all speeds show post-turn drift FAIL -> fix IMU covariance + T1a first"
exit "${FAIL}"
