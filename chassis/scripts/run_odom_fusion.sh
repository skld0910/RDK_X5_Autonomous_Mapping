#!/usr/bin/env bash
# T1b — official EKF only (car_slam_solution / ekf功能包说明).
# Requires T1: run_chassis.sh --no-tf  or  run_chassis_official.sh
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help)
      cat <<EOF
Usage: $0

  Official Wheeltec EKF: /odom + /imu -> /odom_combined + TF odom_combined->base_footprint
  Config: ${SCRIPT_DIR}/../config/ekf_wheeltec_official.yaml

  Legacy flags (--python, --with-bias-corrector) removed — use official path only.
EOF
      exit 0
      ;;
    --python|--with-bias-corrector)
      echo "WARN: $1 is deprecated; using official EKF only (car_slam_solution)."
      shift
      ;;
    *)
      echo "Unknown option: $1 (official path accepts no options)"
      exit 1
      ;;
  esac
done

exec "${SCRIPT_DIR}/run_odom_fusion_official.sh"
