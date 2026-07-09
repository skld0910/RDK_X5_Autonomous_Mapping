#!/usr/bin/env bash
# RDK-side acceptance checks for car SLAM + distributed VM RViz.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
FAIL=0

set +u
source /opt/tros/humble/setup.bash
if [ -f "${WS_YDLIDAR}/install/setup.bash" ]; then
  source "${WS_YDLIDAR}/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null 2>&1 || true
sleep 1

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

check_process() {
  local label="$1"
  local pattern="$2"
  if pgrep -f "${pattern}" >/dev/null 2>&1; then
    pass "${label} running (${pattern})"
  else
    fail "${label} not running (${pattern})"
  fi
}

check_topic_publisher() {
  local topic="$1"
  if timeout 6 ros2 topic hz "${topic}" 2>&1 | grep -qE 'average rate:'; then
    pass "${topic} publishing"
    return 0
  fi
  if ros2 topic info "${topic}" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
    pass "${topic} has publisher (topic info)"
    return 0
  fi
  fail "${topic} has no publisher"
}

check_topic_hz() {
  local topic="$1"
  local min_hz="$2"
  local line
  line="$(timeout 8 ros2 topic hz "${topic}" 2>&1 | grep -E 'average rate:' | tail -1 || true)"
  if [ -n "${line}" ]; then
    local hz
    hz="$(echo "${line}" | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p')"
    if [ -n "${hz}" ] && awk "BEGIN {exit !(${hz} >= ${min_hz})}"; then
      pass "${topic} hz=${hz} (>= ${min_hz})"
    else
      warn "${topic} hz=${hz:-unknown} (expected >= ${min_hz})"
    fi
  else
    fail "${topic} no hz data within 8s"
  fi
}

echo "========== Car SLAM verification (RDK X5) =========="
echo ""

echo "--- Processes ---"
check_process "Chassis driver" 'c30d_driver_node'
if pgrep -f 'imu_yaw_mapper.py' >/dev/null; then
  pass "IMU yaw mapper running (T1a-map)"
else
  fail "IMU yaw mapper not running — mapping needs T1a-map: run_imu_yaw_mapper.sh"
fi
if pgrep -f 'odom_imu_fusion.py' >/dev/null || pgrep -f 'ekf_node' >/dev/null; then
  pass "Mapped odom+IMU fusion running (T1b-map)"
else
  fail "Odom+IMU fusion not running — mapping needs T1b-map: run_odom_fusion_mapped.sh"
fi
check_process "YDLidar driver" 'ydlidar_ros2_driver_node'
check_process "SLAM toolbox" 'async_slam_toolbox'
check_process "Map markers" 'map_to_markers.py'
check_process "Laser TF" 'child-frame-id laser'
echo ""

echo "--- Topics (rate check) ---"
check_topic_hz /odom 5
check_topic_hz /imu 10
check_topic_hz /imu_mapped 10
check_topic_hz /scan 3
check_topic_hz /map 0.1
check_topic_hz /map_markers 0.1
echo ""

echo "--- /scan valid points ---"
python3 <<'PY' || FAIL=1
import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node('verify_scan_points')
msg = None

def cb(m):
    global msg
    msg = m

node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
for _ in range(40):
    rclpy.spin_once(node, timeout_sec=0.2)
    if msg:
        break

if not msg:
    print('  FAIL: no /scan message received')
    sys.exit(1)

valid = sum(1 for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max)
print(f'  frame_id={msg.header.frame_id}  valid_points={valid}  total_bins={len(msg.ranges)}')
if valid < 20:
    print('  FAIL: too few valid scan points (need >> 20)')
    sys.exit(1)
print('  PASS: scan has sufficient points')
node.destroy_node()
rclpy.shutdown()
PY
echo ""

echo "--- TF chain ---"
if python3 "${WS_YDLIDAR}/scripts/wait_for_map_tf.py" 30; then
  pass "TF map -> laser available"
else
  fail "TF map -> laser not available"
fi

python3 <<'PY' || FAIL=1
import sys
import time
import rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('verify_odom_tf')
buffer = Buffer()
TransformListener(buffer, node)
deadline = time.time() + 15.0
ok = False
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buffer.lookup_transform('odom_combined', 'base_footprint', rclpy.time.Time())
        ok = True
        break
    except Exception:
        time.sleep(0.2)
node.destroy_node()
if rclpy.ok():
    rclpy.shutdown()
if ok:
    print('  PASS: TF odom_combined -> base_footprint available')
else:
    print('  FAIL: TF odom_combined -> base_footprint not available')
    sys.exit(1)
PY
echo ""

echo "--- Mapped EKF config ---"
EKF_CFG="${SCRIPT_DIR}/../config/ekf_wheeltec_yaw_mapped.yaml"
if [ -f "${EKF_CFG}" ] && grep -qE '^\s+imu0:\s+/imu_mapped' "${EKF_CFG}"; then
  pass "ekf_wheeltec_yaw_mapped.yaml uses imu0=/imu_mapped"
else
  fail "ekf_wheeltec_yaw_mapped.yaml missing or imu0 != /imu_mapped"
fi
echo ""

echo "--- IMU orientation (Mahony AHRS) ---"
python3 <<'PY' || FAIL=1
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

rclpy.init()
node = Node('verify_imu_orientation')
msg = None

def cb(m):
    global msg
    msg = m

node.create_subscription(Imu, '/imu', cb, 10)
for _ in range(50):
    rclpy.spin_once(node, timeout_sec=0.1)
    if msg and (abs(msg.orientation.w) > 1e-6 or abs(msg.orientation.z) > 1e-6):
        break

if not msg:
    print('  FAIL: no /imu message')
    sys.exit(1)
q = msg.orientation
if abs(q.w) < 1e-6 and abs(q.z) < 1e-6:
    print('  FAIL: /imu has no orientation quaternion — rebuild wheeltec_c30d_driver')
    sys.exit(1)
print(f'  PASS: /imu orientation w={q.w:.4f} z={q.z:.4f} (Mahony AHRS active)')
node.destroy_node()
rclpy.shutdown()
PY
echo ""

echo "--- Map exploration ---"
python3 "${WS_YDLIDAR}/scripts/check_map_status.py" 5 || warn "map status check inconclusive"
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== RDK checks PASSED =========="
else
  echo "========== RDK checks FAILED (see above) =========="
fi

cat <<EOF

--- VM RViz verification (run on VMware Ubuntu) ---

  export ROS_DOMAIN_ID=0
  source /opt/ros/humble/setup.bash
  ros2 topic list | grep -E 'scan|odom|map|tf'
  ros2 topic hz /scan
  ros2 run rviz2 rviz2 -d ${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz

Expected in RViz:
  - Fixed Frame: map
  - Map / MapMarkers: visible
  - LaserScan: Ok (Best Effort QoS), red points visible
  - TF: map, odom_combined, base_footprint, base_link, laser
  - When driving slowly: laser points stay aligned with walls in map frame

  ${SCRIPT_DIR}/verify_imu_fusion.sh

Stop all (RDK):
  ${SCRIPT_DIR}/stop_car.sh

EOF

exit "${FAIL}"
