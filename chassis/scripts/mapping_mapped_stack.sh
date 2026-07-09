#!/usr/bin/env bash
# Shared helpers: official mapping stack (T1 + T1b EKF, no imu_yaw_mapper).
# shellcheck disable=SC2034
MAPPING_MAPPED_STACK_SH=1

is_official_ekf_running() {
  pgrep -f 'ekf_filter_node' >/dev/null 2>&1 || pgrep -f '/ekf_node' >/dev/null 2>&1
}

require_mapped_stack() {
  local script_dir="${1:-}"
  local ok=0
  if ! pgrep -f 'c30d_driver_node' >/dev/null 2>&1; then
    echo "ERROR: T1 chassis not running."
    echo "  Start: ${script_dir}/run_chassis.sh --no-tf"
    ok=1
  fi
  if pgrep -f 'imu_yaw_mapper.py' >/dev/null 2>&1; then
    echo "ERROR: deprecated T1a-map (imu_yaw_mapper) is running — stop it."
    echo "  Run: ${script_dir}/restart_mapped_orientation.sh"
    ok=1
  fi
  if ! is_official_ekf_running; then
    echo "ERROR: T1b EKF not running."
    echo "  Start: ${script_dir}/run_odom_fusion_official.sh --detach"
    ok=1
  fi
  return "${ok}"
}

# Backward-compatible alias
is_mapped_ekf_running() {
  is_official_ekf_running
}

is_imu_yaw_mapper_running() {
  pgrep -f 'imu_yaw_mapper.py' >/dev/null 2>&1
}
