#!/usr/bin/env bash
# Verify RDK stack matches official Wheeltec tutorial (odom_combined, laser frame).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
SLAM_PARAMS="${WS_YDLIDAR}/config/mapper_params_wheeltec_official.yaml"
if [[ ! -f "${SLAM_PARAMS}" ]]; then
  SLAM_PARAMS="${WS_YDLIDAR}/config/mapper_params_rdk.yaml"
fi
FAIL=0

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

echo "========== Official Wheeltec alignment check =========="
echo ""

echo "--- SLAM params ---"
if grep -qE '^\s+odom_frame:\s+odom_combined' "${SLAM_PARAMS}"; then
  pass "$(basename "${SLAM_PARAMS}") odom_frame=odom_combined"
else
  fail "$(basename "${SLAM_PARAMS}") odom_frame is not odom_combined"
fi
echo ""

echo "--- /scan frame_id ---"
python3 <<'PY' || FAIL=1
import math, sys, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node('check_scan_frame')
msg = None

def cb(m):
    global msg
    msg = m

node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
for _ in range(40):
    rclpy.spin_once(node, timeout_sec=0.2)
    if msg:
        break
node.destroy_node()
rclpy.shutdown()
if not msg:
    print('  FAIL: no /scan (start T2)')
    sys.exit(1)
if msg.header.frame_id == 'laser':
    print('  PASS: /scan frame_id=laser')
else:
    print(f'  FAIL: /scan frame_id={msg.header.frame_id!r} (expected laser)')
    sys.exit(1)
PY
echo ""

echo "--- TF odom_combined -> base_footprint ---"
python3 <<'PY' || FAIL=1
import sys, time, rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('check_odom_combined_tf')
buffer = Buffer()
TransformListener(buffer, node)
ok = False
deadline = time.time() + 10.0
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buffer.lookup_transform('odom_combined', 'base_footprint', rclpy.time.Time())
        ok = True
        break
    except Exception:
        time.sleep(0.2)
node.destroy_node()
rclpy.shutdown()
if ok:
    print('  PASS: TF odom_combined -> base_footprint available')
else:
    print('  FAIL: TF odom_combined -> base_footprint missing (start T1a-map + T1b-map, T1 --no-tf)')
    sys.exit(1)
PY
echo ""

echo "--- TF base_footprint -> laser ---"
python3 <<'PY' || FAIL=1
import sys, time, rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('check_laser_tf')
buffer = Buffer()
TransformListener(buffer, node)
ok = False
deadline = time.time() + 10.0
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buffer.lookup_transform('base_footprint', 'laser', rclpy.time.Time())
        ok = True
        break
    except Exception:
        time.sleep(0.2)
node.destroy_node()
rclpy.shutdown()
if ok:
    print('  PASS: TF base_footprint -> laser available')
else:
    print('  FAIL: TF base_footprint -> laser missing (start T3 for static laser TF)')
    sys.exit(1)
PY
echo ""

echo "--- /odom_combined topic ---"
if timeout 6 ros2 topic echo /odom_combined --once 2>/dev/null | grep -q 'frame_id: odom_combined'; then
  pass "/odom_combined published with frame_id=odom_combined"
elif timeout 6 ros2 topic info /odom_combined 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
  pass "/odom_combined has publisher"
else
  fail "/odom_combined not publishing (T1b-map EKF required)"
fi
echo ""

echo "--- T1 must not publish odom TF (use --no-tf) ---"
if pgrep -f 'c30d_driver_node' >/dev/null; then
  if timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | head -5 | grep -q 'Translation'; then
    if pgrep -f 'ekf_node' >/dev/null || pgrep -f 'odom_imu_fusion.py' >/dev/null; then
      warn "TF odom->base_footprint exists — ensure only EKF publishes odom_combined (T1 --no-tf)"
    else
      fail "Chassis publishes odom->base_footprint without EKF — use run_chassis.sh --no-tf + T1b"
    fi
  else
    pass "No raw odom->base_footprint TF from chassis (expected with --no-tf)"
  fi
else
  warn "T1 not running — skipped chassis TF check"
fi
echo ""

echo "--- EKF config file (mapped stack) ---"
EKF_CFG="${SCRIPT_DIR}/../config/ekf_wheeltec_yaw_mapped.yaml"
if grep -qE '^\s+odom_frame:\s+odom_combined' "${EKF_CFG}" \
  && grep -qE '^\s+odom0:\s+/odom' "${EKF_CFG}" \
  && grep -qE '^\s+imu0:\s+/imu_mapped' "${EKF_CFG}"; then
  pass "ekf_wheeltec_yaw_mapped.yaml: odom_combined, odom0=/odom, imu0=/imu_mapped"
else
  fail "ekf_wheeltec_yaw_mapped.yaml not aligned with mapped mapping stack"
fi
echo ""

echo "--- T1a-map process ---"
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  pass "imu_yaw_mapper running (T1a-map)"
else
  fail "imu_yaw_mapper not running — start run_imu_yaw_mapper.sh"
fi
echo ""

echo "--- /imu_mapped topic ---"
if timeout 6 ros2 topic hz /imu_mapped 2>&1 | grep -qE 'average rate:'; then
  pass "/imu_mapped publishing"
elif timeout 6 ros2 topic info /imu_mapped 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
  pass "/imu_mapped has publisher"
else
  fail "/imu_mapped not publishing (T1a-map required)"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== Official alignment PASSED =========="
  exit 0
fi
echo "========== Official alignment FAILED =========="
exit 1
