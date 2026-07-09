#!/usr/bin/env bash
# Restart official EKF (T1b) after driver/URDF changes. Stops deprecated imu_yaw_mapper if running.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

usage() {
  cat <<EOF
Usage: $0

  Restarts T1b official EKF (/odom + /imu -> /odom_combined).
  T1 chassis must already be running (run_chassis.sh --no-tf).

  Orientation is tuned in URDF (mini_4wd_robot.urdf laser_joint / gyro_joint),
  not IMU_YAW_OFFSET. After URDF edits: colcon build + restart T1.

  RViz: Fixed Frame=base_footprint — /scan red dots must align with real walls.
EOF
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  "") ;;
  *)
    echo "WARN: IMU_YAW_OFFSET trials are deprecated. Tune URDF laser_joint yaw instead."
    echo "      Ignoring argument: $1"
    ;;
esac

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: T1 chassis not running."
  echo "  Start: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

echo "=== [1/3] Stop deprecated T1a-map + T1b ==="
pkill -f 'imu_yaw_mapper.py' 2>/dev/null || true
pkill -f 'ekf_node' 2>/dev/null || true
pkill -f 'odom_imu_fusion.py' 2>/dev/null || true
sleep 1
pkill -9 -f 'imu_yaw_mapper.py' 2>/dev/null || true
pkill -9 -f 'ekf_node' 2>/dev/null || true
sleep 0.5

echo "=== [2/3] Start T1b official EKF (detach) ==="
"${SCRIPT_DIR}/run_odom_fusion_official.sh" --force --detach
sleep 3

echo "=== [3/3] Verify odom_combined TF ==="
if ! timeout 8 ros2 topic hz /odom_combined 2>&1 | head -3 | grep -q 'average rate'; then
  echo "WARN: /odom_combined not publishing yet — wait 5s and check: ros2 topic hz /odom_combined"
fi

python3 <<'PY' || exit 1
import math
import sys
import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

def yaw_deg(x, y, z, w):
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))

rclpy.init()
node = rclpy.create_node('restart_official_check')
buf = Buffer()
TransformListener(buf, node)
yaw = None
for _ in range(40):
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform(
            'odom_combined', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.3)
        )
        q = t.transform.rotation
        yaw = yaw_deg(q.x, q.y, q.z, q.w)
        break
    except Exception:
        pass
node.destroy_node()
rclpy.shutdown()
if yaw is None:
    print('FAIL: odom_combined -> base_footprint TF not available')
    sys.exit(1)
print(f'OK: odom_combined -> base_footprint yaw = {yaw:.2f} deg (expect ~0 when car straight)')
PY

echo ""
echo "Next: face a wall, RViz Fixed Frame=base_footprint — red scan dots on wall."
echo "  ${SCRIPT_DIR}/verify_wall_scan_alignment.sh"
echo "Tune URDF if needed: ros2_ws/src/wheeltec_c30d_driver/urdf/mini_4wd_robot.urdf"
