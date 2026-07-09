#!/usr/bin/env bash
# Main entry: power-on mapping guide + step checks (multi-terminal workflow).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
RVIZ_CFG="${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

check_t1() {
  echo "=== Check T1 (chassis /odom) ==="
  if ! pgrep -f 'c30d_driver_node' >/dev/null; then
    echo "FAIL: chassis driver not running"
    return 1
  fi
  wait_for_topic_with_progress /odom 20
}

check_t2() {
  echo "=== Check T2 (lidar /scan) ==="
  if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
    echo "FAIL: ydlidar driver not running"
    return 1
  fi
  wait_for_topic_with_progress /scan 20
}

check_t3() {
  echo "=== Check T3 (SLAM full stack) ==="
  "${SCRIPT_DIR}/verify_car_slam.sh"
}

check_motion() {
  echo "=== Check motion profile alignment (teleop / smoother / SLAM / driver) ==="
  "${SCRIPT_DIR}/verify_mapping_motion_alignment.sh"
}

print_guide() {
  cat <<EOF
========================================
  Car SLAM mapping — multi-terminal steps
========================================

Ports: CHASSIS=${CHASSIS_PORT}  LIDAR=${LIDAR_PORT}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID}

--- T1: Chassis (new terminal, foreground) ---
${SCRIPT_DIR}/run_chassis.sh --no-tf
# NOTE: Start T1 only once per session. If already running in another terminal, skip this step.

--- T1b: Official EKF (required, new terminal) ---
${SCRIPT_DIR}/run_odom_fusion_official.sh
# /odom + /imu -> TF odom_combined->base_footprint (Mahony dt fix + URDF static TF)

--- Wall / orientation verify (car facing wall, before T3) ---
${SCRIPT_DIR}/verify_wall_scan_alignment.sh
${SCRIPT_DIR}/verify_default_orientation.sh

--- T2: Lidar (new terminal, foreground) ---
${WS_YDLIDAR}/scripts/run_ydlidar_sdk.sh

Verify:
  ${SCRIPT_DIR}/start_mapping.sh --check t2

--- T3: SLAM (new terminal, foreground) ---
${WS_YDLIDAR}/scripts/run_slam_on_car.sh

Verify:
  ${SCRIPT_DIR}/start_mapping.sh --check t3

--- T4a: cmd_vel smoother (RDK, background — required for VM teleop) ---
${SCRIPT_DIR}/run_cmd_vel_smoother.sh &

--- VM: RViz (monitor only, optional) ---
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
ros2 run rviz2 rviz2 -d ${RVIZ_CFG}

--- T6: RDK mapping teleop (default — 0.5 rad/s, matches yaw mapping calibration) ---
${SCRIPT_DIR}/run_teleop_calibrated.sh
# Hold j/l while turning (no latch). Slow/latch fallback: ${SCRIPT_DIR}/run_teleop_mapping.sh

--- VM fallback teleop (optional, not latch) ---
${SCRIPT_DIR}/run_teleop_vm_keyboard.sh  # copy to VM if needed

--- Optional: full mapping acceptance (alignment + stutter + VM) ---
${SCRIPT_DIR}/run_mapping_acceptance.sh

--- Optional: motion param alignment only ---
${SCRIPT_DIR}/start_mapping.sh --check motion

--- Optional: diagnose turn stutter ---
${SCRIPT_DIR}/test_smooth_turn.sh

--- Save map (RDK, while T3 running) ---
${SCRIPT_DIR}/save_map.sh my_room

--- Stop all ---
${SCRIPT_DIR}/stop_car.sh

Note: Do NOT use run_car_mapping.sh for daily mapping (experimental/slow).
      Use this multi-terminal flow instead.

EOF
}

case "${1:-}" in
  --check)
    case "${2:-}" in
      t1) check_t1 ;;
      t2) check_t2 ;;
      t3|all) check_t3 ;;
      motion) check_motion ;;
      *)
        echo "Usage: $0 --check t1|t2|t3|motion|all"
        exit 1
        ;;
    esac
    ;;
  --stop)
    "${SCRIPT_DIR}/stop_car.sh"
    ;;
  -h|--help)
    cat <<EOF
Usage: $0 [--check t1|t2|t3|motion|all] [--stop]

  (no args)  Stop old nodes, wait USB, preflight, print T1~T4 commands
  --check t1 Verify chassis /odom
  --check t2 Verify lidar /scan
  --check t3 Full verify_car_slam.sh
  --check motion  Teleop/smoother/SLAM/driver param alignment
  --stop     stop_car.sh
EOF
    ;;
  "")
    "${SCRIPT_DIR}/stop_car.sh"
    "${SCRIPT_DIR}/wait_usb_ready.sh" 60
    "${SCRIPT_DIR}/preflight_mapping.sh"
    echo ""
    print_guide
    ;;
  *)
    echo "Unknown option: $1"
    echo "Run: $0 --help"
    exit 1
    ;;
esac
