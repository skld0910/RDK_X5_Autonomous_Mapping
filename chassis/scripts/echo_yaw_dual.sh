#!/usr/bin/env bash
# Simple mapped yaw monitor for SLAM (physical angle + RViz TF).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

MAP_ENV="${SCRIPT_DIR}/../config/imu_yaw_mapping.env"
if [[ -f "${MAP_ENV}" ]]; then
  # shellcheck disable=SC1091
  source "${MAP_ENV}"
fi

WITH_TF=1
ZERO=1
VERBOSE=0
RATE=5.0

usage() {
  cat <<EOF
Usage: $0 [--no-tf] [--no-zero] [--verbose] [--rate HZ]

  Single-line refresh (no terminal garble):
    物理转角(映射): +194.33°   |   RViz/SLAM TF: +195.20°

  Defaults: --zero --with-tf (stop robot still before start).

  Requires T1 + T1a-map + T1b-map for RViz/SLAM TF line.

Examples:
  $0
  $0 --no-zero
  $0 --verbose
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --with-tf) WITH_TF=1; shift ;;
    --no-tf) WITH_TF=0; shift ;;
    --zero) ZERO=1; shift ;;
    --no-zero) ZERO=0; shift ;;
    --verbose) VERBOSE=1; shift ;;
    --rate) RATE="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if ! is_c30d_driver_running; then
  echo "ERROR: T1 chassis not running — no /imu."
  echo "  Start: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

YAW_SCALE="${IMU_YAW_SCALE:-2.5714285714}"
RAW_TOPIC="${IMU_MAP_INPUT:-imu}"
MAPPED_TOPIC="${IMU_MAP_OUTPUT:-imu_mapped}"

ARGS=(
  --raw-topic "${RAW_TOPIC}"
  --mapped-topic "${MAPPED_TOPIC}"
  --yaw-scale "${YAW_SCALE}"
  --rate "${RATE}"
)
if [ "${WITH_TF}" -eq 1 ]; then
  ARGS+=(--with-tf)
fi
if [ "${ZERO}" -eq 1 ]; then
  ARGS+=(--zero)
fi
if [ "${VERBOSE}" -eq 1 ]; then
  ARGS+=(--verbose)
fi

echo "航向监视 (建图用). Ctrl+C 停止."
echo "  朝向 = 0~360°；累计 = 开终端 --zero 后共转多少度"
echo "  映射朝向 ≈ 物理；RViz 朝向 = RViz/SLAM 实际 TF"
if [ "${ZERO}" -eq 1 ]; then
  echo "  已 --zero：请确认机器人已停稳"
fi
echo ""

exec python3 "${SCRIPT_DIR}/yaw_dual_monitor.py" "${ARGS[@]}"
