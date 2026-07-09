#!/usr/bin/env bash
# Compare yaw in odom_combined (EKF/mapped) vs map (SLAM) during one in-place turn.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

WZ="${WZ:--0.5}"
SLAM_RUNNING=0

usage() {
  cat <<EOF
Usage: $0 [--wz RAD_S]

  Requires T1(--no-tf) + T1a-map + T1b-map. Optional T3 SLAM for map frame.
  Runs one closed-loop 90 deg turn; prints EKF vs SLAM yaw delta side-by-side.

  EKF layer:  tf2_echo odom_combined base_footprint
  SLAM layer: tf2_echo map base_footprint (needs run_slam_on_car.sh)
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --wz) WZ="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

read_yaw_deg() {
  local parent="$1" child="$2"
  python3 - "$parent" "$child" <<'PY'
import math, sys
import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

def yaw_from_quat(x, y, z, w):
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

parent, child = sys.argv[1], sys.argv[2]
rclpy.init()
node = rclpy.create_node('verify_ekf_slam_yaw')
buf = Buffer()
listener = TransformListener(buf, node)
deadline = node.get_clock().now().nanoseconds + 5_000_000_000
yaw = None
while node.get_clock().now().nanoseconds < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform(parent, child, rclpy.time.Time(), timeout=Duration(seconds=0.2))
        q = t.transform.rotation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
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

if ! is_c30d_driver_running; then
  echo "ERROR: T1 not running — run_chassis.sh --no-tf"
  exit 1
fi
if ! pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: T1a-map not running"
  exit 1
fi
if ! pgrep -f 'ekf_node' >/dev/null; then
  echo "ERROR: T1b-map not running"
  exit 1
fi

if pgrep -f 'slam_toolbox' >/dev/null; then
  SLAM_RUNNING=1
fi

echo "=== EKF vs SLAM yaw split (one 90 deg turn, wz=${WZ}) ==="
echo "  SLAM running: $([ "${SLAM_RUNNING}" -eq 1 ] && echo yes || echo no)"
echo ""

EKF0="$(read_yaw_deg odom_combined base_footprint)" || { echo "ERROR: no odom_combined TF"; exit 1; }
MAP0=""
if [ "${SLAM_RUNNING}" -eq 1 ]; then
  MAP0="$(read_yaw_deg map base_footprint)" || echo "WARN: map TF not ready yet"
fi
echo "Start  EKF yaw: ${EKF0} deg"
[ -n "${MAP0}" ] && echo "Start  MAP yaw: ${MAP0} deg"
echo ""

TURN_LOG="$(mktemp)"
python3 "${SCRIPT_DIR}/turn_to_angle.py" \
  --angle 90 --wz "${WZ}" --tol 2.0 \
  --drift-sec 0 --drift-tol 99 --settle-sec 0.3 --timeout 90.0 \
  2>&1 | tee "${TURN_LOG}" || true

EKF_D="$(grep 'fused Δyaw (SLAM TF)' "${TURN_LOG}" | tail -1 | sed -E 's/.* ([+-][0-9.]+) deg/\1/')"
rm -f "${TURN_LOG}"
if [ -z "${EKF_D}" ]; then
  echo "ERROR: could not parse EKF Δyaw from turn_to_angle"
  exit 1
fi

if [ "${SLAM_RUNNING}" -eq 1 ]; then
  sleep 0.3
  EKF1="$(read_yaw_deg odom_combined base_footprint)" || true
  MAP1="$(read_yaw_deg map base_footprint)" || true
fi

echo ""
echo "--- Results ---"
echo "  EKF Δyaw @stop (odom_combined): ${EKF_D} deg  (expect ~90)"
if [ -n "${MAP0}" ] && [ -n "${MAP1}" ] && [ -n "${EKF1}" ]; then
  MAP_D="$(normalize_delta_deg "${MAP0}" "${MAP1}")"
  GAP="$(normalize_delta_deg "${EKF1}" "${MAP1}")"
  echo "  MAP Δyaw (map frame):     ${MAP_D} deg"
  echo "  Final yaw gap EKF-MAP:    ${GAP} deg  (SLAM correction; |gap|>15 => map/RViz issue)"
  if python3 - "${GAP}" <<'PY'
import sys
print(0 if abs(float(sys.argv[1])) <= 15.0 else 1)
PY
  then
    echo "  SLAM layer: aligned with EKF (within 15 deg)"
  else
    echo "  SLAM layer: diverged from EKF — use Fixed Frame=odom_combined in RViz or re-scan"
  fi
else
  echo "  MAP layer: skipped (start T3 run_slam_on_car.sh for SLAM comparison)"
fi
