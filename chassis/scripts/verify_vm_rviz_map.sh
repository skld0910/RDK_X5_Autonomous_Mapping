#!/usr/bin/env bash
# VM-side: verify /map and /map_markers visible over ROS2 DDS (run on VMware Ubuntu).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/vm_mapping_env.sh"

WAIT_SEC="${1:-10}"
FAIL=0

pass() { echo "  PASS: $*"; }
fail() { echo "  FAIL: $*"; FAIL=1; }
warn() { echo "  WARN: $*"; }

echo "========== VM RViz map visibility check =========="
echo "  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo ""

echo "--- Topic publishers (from RDK) ---"
for topic in /scan /map /map_markers /odom_combined; do
  if topic_has_publisher "${topic}"; then
    pass "${topic} has publisher"
  else
    fail "${topic} no publisher — check VM bridge network and RDK stack"
  fi
done
echo ""

echo "--- /map content (Transient Local QoS) ---"
python3 <<PY
import sys
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

wait = float("${WAIT_SEC}")
rclpy.init()
node = Node('verify_vm_map')
msg = None
qos = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)

def cb(m):
    global msg
    msg = m

node.create_subscription(OccupancyGrid, '/map', cb, qos)
deadline = time.time() + wait
while time.time() < deadline and msg is None:
    rclpy.spin_once(node, timeout_sec=0.2)

if msg is None:
    print('  FAIL: no /map message on VM (RDK SLAM empty or DDS blocked)')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1)

res = msg.info.resolution
w, h = msg.info.width, msg.info.height
occ = sum(1 for v in msg.data if v > 50)
free = sum(1 for v in msg.data if v == 0)
print(f'  /map resolution={res}  size={w}x{h}  occupied={occ}  free={free}')
if res <= 0 or w == 0 or h == 0:
    print('  FAIL: /map grid empty (Resolution=0 in RViz) — move RDK robot, restart T3')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1)
if occ + free == 0:
    print('  WARN: map received but no cells explored — drive robot on RDK first')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(2)
print('  PASS: /map valid on VM')
node.destroy_node()
rclpy.shutdown()
PY
map_rc=$?
if [ "${map_rc}" -eq 0 ]; then
  pass "/map grid valid on VM"
elif [ "${map_rc}" -eq 2 ]; then
  warn "/map on VM but not explored yet"
  FAIL=1
else
  fail "/map not received on VM"
  FAIL=1
fi
echo ""

echo "--- /map_markers ---"
if timeout "${WAIT_SEC}" ros2 topic echo /map_markers --once 2>/dev/null | grep -q 'frame_id:'; then
  pass "/map_markers received (use MapMarkers display if Map shows Warn)"
else
  warn "/map_markers not received — enable Map display or check map_to_markers on RDK"
fi
echo ""

if [ "${FAIL}" -eq 0 ]; then
  echo "========== VM map visibility OK =========="
  echo "Start RViz:"
  echo "  ros2 run rviz2 rviz2 -d ~/Desktop/rdk_x5_slam_vm.rviz"
  echo "  or: ~/vm_mapping/config/rdk_x5_slam_vm.rviz"
  echo "If Map shows Resolution=0 but MapMarkers visible — use MapMarkers layer."
  exit 0
fi

echo "========== VM map visibility FAILED =========="
echo "  RDK: ${SCRIPT_DIR}/verify_rdk_map_publishing.sh"
echo "  VM:  export ROS_DOMAIN_ID=0; ros2 topic list | grep map"
exit 1
