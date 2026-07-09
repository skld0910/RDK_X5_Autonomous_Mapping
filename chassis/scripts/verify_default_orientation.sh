#!/usr/bin/env bash
# Default RViz/TF orientation check — workplace_qing aligned (raw /imu, URDF static TF).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

ORIENT_ENV="${SCRIPT_DIR}/../config/imu_orientation.env"
if [[ -f "${ORIENT_ENV}" ]]; then
  # shellcheck disable=SC1091
  source "${ORIENT_ENV}"
fi

usage() {
  cat <<EOF
Usage: $0

  Reads odom_combined->base_footprint yaw and /imu angular_velocity.z.
  CCW turn (j): yaw increases, gz > 0.

  Mount angles: mini_4wd_robot.urdf (not IMU_YAW_OFFSET).
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if ! is_c30d_driver_running; then
  echo "ERROR: T1 not running — run_chassis.sh --no-tf"
  exit 1
fi
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  echo "ERROR: deprecated imu_yaw_mapper running — run restart_mapped_orientation.sh"
  exit 1
fi
if ! pgrep -f 'ekf_node' >/dev/null; then
  echo "ERROR: T1b EKF not running — run_odom_fusion_official.sh"
  exit 1
fi

RC=0
python3 <<'PY' || RC=1
import math
import sys
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(x, y, z, w):
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


rclpy.init()
node = rclpy.create_node('verify_default_orientation')
buf = Buffer()
listener = TransformListener(buf, node)
imu_msg = None


def on_imu(m):
    global imu_msg
    imu_msg = m


node.create_subscription(Imu, '/imu', on_imu, qos_profile_sensor_data)

yaw_deg = None
laser_yaw = None
for _ in range(50):
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform(
            'odom_combined', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2)
        )
        q = t.transform.rotation
        yaw_deg = yaw_from_quat(q.x, q.y, q.z, q.w)
        lt = buf.lookup_transform(
            'base_footprint', 'laser', rclpy.time.Time(), timeout=Duration(seconds=0.2)
        )
        lq = lt.transform.rotation
        laser_yaw = yaw_from_quat(lq.x, lq.y, lq.z, lq.w)
        break
    except Exception:
        pass

print('=== Default orientation check ===')
print('')
ok = yaw_deg is not None
if ok:
    print(f'  TF yaw (odom_combined -> base_footprint): {yaw_deg:+.2f} deg')
    if laser_yaw is not None:
        print(f'  TF yaw (base_footprint -> laser): {laser_yaw:+.2f} deg (from URDF)')
else:
    print('  FAIL: cannot read odom_combined -> base_footprint TF')

if imu_msg is not None:
    gz = imu_msg.angular_velocity.z
    print(f'  /imu angular_velocity.z now: {gz:+.4f} rad/s')
    print('  Turn CCW (j): gz should become positive; CW (l): negative')
else:
    print('  WARN: no /imu sample yet')

node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
PY
RC=$?

echo ''
echo '  Active config (config/imu_orientation.env):'
if [[ -f "${ORIENT_ENV}" ]]; then
  grep -E '^IMU_GZ_SIGN=' "${ORIENT_ENV}" | sed 's/^/    /'
else
  echo '    (file missing — using defaults)'
fi
echo ''
echo "  Wall alignment: ${SCRIPT_DIR}/verify_wall_scan_alignment.sh (Fixed Frame=base_footprint)"
echo '  Tune laser mount: urdf/mini_4wd_robot.urdf laser_joint rpy'
echo '  If turn sign wrong: IMU_GZ_SIGN=-1, restart T1 + T1b'
exit "${RC}"
