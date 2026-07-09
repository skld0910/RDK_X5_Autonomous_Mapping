#!/usr/bin/env bash
# Verify IMU yaw mapping: 4x closed-loop 90 deg turns on mapped odom_combined TF.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

WZ="${WZ:--0.5}"
TOL="${TOL:-10.0}"
PAUSE_SEC="${PAUSE_SEC:-0.5}"
STEPS=4

usage() {
  cat <<EOF
Usage: $0 [--wz RAD_S] [--tol DEG] [--pause SEC]

  Requires T1 (--no-tf) + T1a-map (run_imu_yaw_mapper.sh) + T1b-map (run_odom_fusion_mapped.sh).
  Runs ${STEPS} consecutive 90 deg CW turns; reports cumulative TF yaw after each step.
  PASS: each step cumulative |Δyaw| within target ±${TOL} deg (0, 90, 180, 270, 360).

  Watch tf2_echo in another terminal; confirm physical robot also turns ~90 deg per step.
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --wz) WZ="$2"; shift 2 ;;
    --tol) TOL="$2"; shift 2 ;;
    --pause) PAUSE_SEC="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if ! is_c30d_driver_running; then
  echo "ERROR: T1 chassis not running."
  echo "  Start: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

if ! pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: T1a-map not running."
  echo "  Start: ${SCRIPT_DIR}/run_imu_yaw_mapper.sh"
  exit 1
fi

if ! pgrep -f 'ekf_filter_node' >/dev/null && ! pgrep -f '/ekf_node' >/dev/null; then
  echo "ERROR: T1b-map EKF not running."
  echo "  Start: ${SCRIPT_DIR}/run_odom_fusion_mapped.sh"
  exit 1
fi

read_yaw_deg() {
  python3 - <<'PY'
import math
import sys
import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

def yaw_from_quat(x, y, z, w):
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

rclpy.init()
node = rclpy.create_node('verify_yaw_read')
buf = Buffer()
listener = TransformListener(buf, node)
deadline = node.get_clock().now().nanoseconds + 5_000_000_000
yaw = None
while node.get_clock().now().nanoseconds < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform('odom_combined', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2))
        q = t.transform.rotation
        yaw = math.degrees(yaw_from_quat(q.x, q.y, q.z, q.w))
        break
    except Exception:
        pass
node.destroy_node()
rclpy.shutdown()
if yaw is None:
    sys.exit(2)
print(f"{yaw:.3f}")
PY
}

normalize_delta_deg() {
  python3 - "$1" "$2" <<'PY'
import math, sys
a, b = float(sys.argv[1]), float(sys.argv[2])
d = math.degrees(math.atan2(math.sin(math.radians(b-a)), math.cos(math.radians(b-a))))
print(f"{d:.3f}")
PY
}

echo "=== IMU yaw mapping verification (${STEPS}x 90 deg) ==="
echo "  wz=${WZ} rad/s  tol=±${TOL} deg  pause=${PAUSE_SEC}s between steps"
echo ""

YAW0="$(read_yaw_deg)" || {
  echo "ERROR: cannot read odom_combined->base_footprint TF"
  exit 1
}
echo "Start TF yaw: ${YAW0} deg (reference)"
echo ""

PASS_ALL=1
CUM_MAG=0

for step in $(seq 1 "${STEPS}"); do
  CUM_TARGET=$((step * 90))
  echo "--- Step ${step}/${STEPS}: closed-loop turn 90 deg (cumulative target ${CUM_TARGET} deg physical) ---"
  TURN_LOG="$(mktemp)"
  if ! python3 "${SCRIPT_DIR}/turn_to_angle.py" \
    --angle 90 \
    --wz "${WZ}" \
    --tol 2.0 \
    --drift-sec 0 \
    --drift-tol 99 \
    --settle-sec 0.3 \
    --timeout 90.0 2>&1 | tee "${TURN_LOG}"; then
    echo "WARN: turn_to_angle step ${step} reported FAIL (continuing measurement)"
  fi

  STEP_DELTA="$(grep 'fused Δyaw (SLAM TF)' "${TURN_LOG}" | tail -1 | sed -E 's/.* ([+-][0-9.]+) deg/\1/')"
  rm -f "${TURN_LOG}"
  if [ -z "${STEP_DELTA}" ]; then
    echo "ERROR: could not parse fused Δyaw from turn_to_angle output"
    exit 1
  fi

  CUM_MAG="$(python3 - "${CUM_MAG}" "${STEP_DELTA}" <<'PY'
import sys
c, s = abs(float(sys.argv[1])), abs(float(sys.argv[2]))
print(f"{c + s:.3f}")
PY
)"
  ERR="$(python3 - "${CUM_MAG}" "${CUM_TARGET}" <<'PY'
import math, sys
d, t = float(sys.argv[1]), float(sys.argv[2])
print(f"{abs(d - t):.3f}")
PY
)"

  echo "  Step Δyaw @stop: ${STEP_DELTA} deg  cumulative: ${CUM_MAG} deg (expect ~${CUM_TARGET} deg)"
  echo "  |cumulative| error vs target: ${ERR} deg"

  if python3 - "${ERR}" "${TOL}" <<'PY'
import sys
sys.exit(0 if float(sys.argv[1]) <= float(sys.argv[2]) else 1)
PY
  then
    echo "  step ${step}: PASS"
  else
    echo "  step ${step}: FAIL (tune IMU_YAW_SCALE in config/imu_yaw_mapping.env)"
    PASS_ALL=0
  fi
  echo ""
done

echo "=== Summary ==="
if [ "${PASS_ALL}" -eq 1 ]; then
  echo "RESULT: PASS — mapped TF advances ~90 deg per physical turn."
  echo "Confirm visually: robot body should align with room corners each step."
  exit 0
fi

echo "RESULT: FAIL — adjust IMU_YAW_SCALE (try 2.5126 from measured mean) and restart mapper+EKF."
exit 1
