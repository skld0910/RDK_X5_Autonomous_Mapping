#!/usr/bin/env bash
# Phase-4: in-place turn yaw calibration gate (fused vs IMU, target <5 deg error at end).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WZ="${1:-0.22}"
DURATION="${2:-5}"

echo "=== Yaw calibration gate (turn wz=${WZ}, ${DURATION}s) ==="
echo "Requires clear floor space. Robot will rotate in place."
echo ""

"${SCRIPT_DIR}/verify_imu_fusion.sh" "${WZ}" "${DURATION}"
echo ""
echo "Optional: mark floor, rotate ~360 deg physically, compare fused yaw in RViz."
echo "Pass line: fused TF tracks IMU (see check_odom_turn.py output above)."
