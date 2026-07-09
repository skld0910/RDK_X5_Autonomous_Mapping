#!/usr/bin/env bash
# =============================================================================
# run_slam_on_car.sh — T3 车载 SLAM（slam_toolbox online_async）
#
# 发布：/map
# 前置：T1 底盘（/odom）、T1b EKF（/odom_combined）、T2 雷达（/scan）
# 禁止：与已废弃的 imu_yaw_mapper 同时运行
# 参数：lidar/config/mapper_params_wheeltec_official.yaml
# =============================================================================
set -eo pipefail

_LIDAR_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${_LIDAR_SCRIPT_DIR}/.." && pwd)"
SCRIPT_DIR="$(cd "${WS}/../chassis/scripts" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running. Start T1 first:"
  echo "  ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "ERROR: lidar not running. Start T2 first:"
  echo "  ${WS}/scripts/run_ydlidar_sdk.sh"
  exit 1
fi

if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: deprecated T1a-map (imu_yaw_mapper) is running."
  echo "  Stop it and use official EKF: ${SCRIPT_DIR}/restart_mapped_orientation.sh"
  exit 1
fi

if ! wait_for_topic_with_progress /odom 15; then
  echo "ERROR: /odom not publishing. Check chassis and Motor enable on OLED."
  exit 1
fi

if ! wait_for_topic_with_progress /scan 15; then
  echo "ERROR: /scan not publishing. Check lidar USB and T2 terminal."
  exit 1
fi

# Kill legacy standalone laser static TF (laser is in URDF via robot_state_publisher).
if pgrep -f 'child-frame-id laser' >/dev/null; then
  echo "NOTE: stopping legacy static_transform_publisher for laser (URDF owns laser TF)."
  pkill -f 'child-frame-id laser' 2>/dev/null || true
  sleep 0.5
fi
if pgrep -f 'child-frame-id laser_frame' >/dev/null; then
  pkill -f 'child-frame-id laser_frame' 2>/dev/null || true
  sleep 0.5
fi

if ! pgrep -f 'map_to_markers.py' >/dev/null; then
  python3 "${WS}/scripts/map_to_markers.py" &
  sleep 0.5
fi

echo "Waiting for official EKF TF (odom_combined -> base_footprint)..."
if ! pgrep -f 'ekf_node' >/dev/null && ! pgrep -f 'odom_imu_fusion.py' >/dev/null; then
  echo "ERROR: T1b EKF not running. Start before T3:"
  echo "  ${SCRIPT_DIR}/run_odom_fusion_official.sh --detach"
  exit 1
fi

if ! wait_for_topic_with_progress /odom_combined 15; then
  echo "ERROR: /odom_combined not publishing. Start T1b: run_odom_fusion_official.sh"
  exit 1
fi

python3 <<'PY' || exit 1
import sys, time, rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('wait_odom_combined_tf')
buf = Buffer()
TransformListener(buf, node)
ok = 0
deadline = time.time() + 15.0
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buf.lookup_transform('odom_combined', 'base_footprint', rclpy.time.Time())
        buf.lookup_transform('base_footprint', 'laser', rclpy.time.Time())
        ok += 1
        if ok >= 5:
            break
    except Exception:
        time.sleep(0.2)
node.destroy_node()
rclpy.shutdown()
if ok >= 5:
    print('OK: odom_combined -> base_footprint + base_footprint -> laser TF stable')
else:
    print('ERROR: TF not ready — start T1(--no-tf) + T1b EKF + ensure URDF laser_joint published')
    sys.exit(1)
PY

sleep 2

SLAM_PARAMS="${WS}/config/mapper_params_wheeltec_official.yaml"

SMEAR_VAL="$(grep -E '^\s+correlation_search_space_smear_deviation:' "${SLAM_PARAMS}" \
  | head -1 | awk '{print $2}' | tr -d '\r\n' | xargs)"
if [ -z "${SMEAR_VAL}" ]; then
  echo "ERROR: correlation_search_space_smear_deviation not found in ${SLAM_PARAMS}"
  exit 1
fi

export SMEAR_VAL
python3 -c '
import os
import sys

v = float(os.environ["SMEAR_VAL"])
if not (0.005 < v <= 0.1):
    print(f"ERROR: correlation_search_space_smear_deviation={v} out of range (0.005, 0.1]")
    print("  slam_toolbox will crash on startup — fix mapper_params_wheeltec_official.yaml")
    sys.exit(1)
print(f"OK: correlation_search_space_smear_deviation={v}")
'

cleanup_slam_launch() {
  if [ -n "${LAUNCH_PID:-}" ] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill "${LAUNCH_PID}" 2>/dev/null || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup_slam_launch EXIT INT TERM

echo "Starting slam_toolbox (official odom_frame=odom_combined, scan frame=laser)..."
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:="${SLAM_PARAMS}" &
LAUNCH_PID=$!

sleep 5
if ! pgrep -f 'async_slam_toolbox' >/dev/null; then
  echo "ERROR: SLAM startup failed — async_slam_toolbox not running."
  echo "  Check mapper params in ${SLAM_PARAMS}"
  echo "  Common cause: correlation_search_space_smear_deviation > 0.1"
  echo "  Running processes:"
  pgrep -af 'slam_toolbox|async_slam' || true
  wait "${LAUNCH_PID}" 2>/dev/null || true
  exit 1
fi

echo "OK: slam_toolbox running (pid $(pgrep -f 'async_slam_toolbox' | head -1))"
trap - EXIT INT TERM
wait "${LAUNCH_PID}"
