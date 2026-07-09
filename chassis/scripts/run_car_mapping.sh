#!/usr/bin/env bash
# EXPERIMENTAL one-shot launcher. Prefer: start_mapping.sh (multi-terminal, stable).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "NOTE: For daily mapping use: ${SCRIPT_DIR}/start_mapping.sh"
echo "      This one-shot script may be slow or silent on failures."
echo ""

WS_YDLIDAR="/root/workspace/ydlidar_ws"
NO_SLAM=0

while [ $# -gt 0 ]; do
  case "$1" in
    --no-slam) NO_SLAM=1; shift ;;
    -h|--help)
      cat <<EOF
Usage: $0 [--no-slam]

  --no-slam   Start chassis + lidar only (skip SLAM)

After success:
  Teleop:  ${SCRIPT_DIR}/run_teleop.sh
  VM RViz: ros2 run rviz2 rviz2 -d ${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz
EOF
      exit 0
      ;;
    *) echo "Unknown option: $1"; exit 1 ;;
  esac
done

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null 2>&1 || true
sleep 1

wait_for_topic() {
  local topic="$1"
  local timeout="${2:-45}"
  wait_for_topic_with_progress "${topic}" "${timeout}"
}

echo "=== [1/5] Stop existing car nodes ==="
"${SCRIPT_DIR}/stop_car.sh"

echo ""
echo "=== [2/5] Detect serial ports ==="
"${SCRIPT_DIR}/detect_usb_ports.sh"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/source_car_ports.sh"
echo "Using CHASSIS_PORT=${CHASSIS_PORT}, LIDAR_PORT=${LIDAR_PORT}"

echo ""
echo "=== [3/5] Start chassis on ${CHASSIS_PORT} ==="
export CHASSIS_PORT
ros2 launch wheeltec_c30d_driver wheeltec_robot.launch.py >>/tmp/chassis_launch.log 2>&1 &
CHASSIS_PID=$!
sleep 15

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis driver failed to start. See /tmp/chassis_launch.log"
  exit 1
fi

if ! wait_for_topic /odom 60; then
  echo "ERROR: /odom not publishing. Check Motor enable on OLED and ${CHASSIS_PORT}."
  kill "${CHASSIS_PID}" 2>/dev/null || true
  exit 1
fi

echo ""
echo "=== [4/5] Start lidar on ${LIDAR_PORT} ==="
"${WS_YDLIDAR}/scripts/run_ydlidar_sdk.sh" >>/tmp/ydlidar_driver.log 2>&1 &
LIDAR_PID=$!
sleep 5
if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "ERROR: lidar driver exited immediately. Log:"
  tail -20 /tmp/ydlidar_driver.log 2>/dev/null || true
  kill "${CHASSIS_PID}" 2>/dev/null || true
  exit 1
fi

if ! wait_for_topic /scan 45; then
  echo "ERROR: /scan not publishing. Check ${LIDAR_PORT} and lidar power."
  echo "  Lidar log: tail -50 /tmp/ydlidar_driver.log"
  "${SCRIPT_DIR}/stop_car.sh"
  exit 1
fi

if [ "${NO_SLAM}" -eq 0 ]; then
  echo ""
  echo "=== [5/5] Start SLAM ==="
  if pgrep -f 'child-frame-id laser' >/dev/null || pgrep -f 'child-frame-id laser_frame' >/dev/null; then
    pkill -f 'child-frame-id laser' 2>/dev/null || true
    pkill -f 'child-frame-id laser_frame' 2>/dev/null || true
    sleep 0.5
  fi
  ros2 run tf2_ros static_transform_publisher \
    --x 0.031 --y 0 --z 0.155 --roll 0 --pitch 0 --yaw 3.1415 \
    --frame-id base_footprint --child-frame-id laser &
  sleep 0.5

  if ! pgrep -f 'map_to_markers.py' >/dev/null; then
    python3 "${WS_YDLIDAR}/scripts/map_to_markers.py" &
    sleep 0.5
  fi

  ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=false \
    slam_params_file:=/root/workspace/ydlidar_ws/config/mapper_params_rdk.yaml &
  sleep 3

  if wait_for_topic /map 20; then
    echo "OK: /map publishing"
  else
    echo "WARN: /map not yet publishing (SLAM may still be initializing)"
  fi

  echo "Waiting for TF map -> laser ..."
  if python3 "${WS_YDLIDAR}/scripts/wait_for_map_tf.py" 30; then
    echo "OK: TF map -> laser ready"
  else
    echo "WARN: TF map -> laser not ready; run ${SCRIPT_DIR}/verify_car_slam.sh for details"
  fi
else
  echo ""
  echo "=== [5/5] Skipped SLAM (--no-slam) ==="
fi

echo ""
echo "=== Car ready ==="
echo "  CHASSIS: ${CHASSIS_PORT}"
echo "  LIDAR:   ${LIDAR_PORT}"
echo ""
echo "Verify (RDK):"
echo "  ${SCRIPT_DIR}/verify_car_slam.sh"
echo ""
echo "Drive:"
echo "  ${SCRIPT_DIR}/run_teleop.sh"
echo ""
echo "VM RViz:"
echo "  ros2 run rviz2 rviz2 -d ${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz"
echo ""
echo "Stop all:"
echo "  ${SCRIPT_DIR}/stop_car.sh"

wait "${CHASSIS_PID}"
