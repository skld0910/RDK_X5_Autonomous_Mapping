#!/usr/bin/env bash
# Diagnose smooth in-place turn: constant angular.z at 20 Hz (requires T1).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults

PROFILE_WZ="$(grep -E '^angular_speed:' "${SCRIPT_DIR}/../config/mapping_motion_profile.yaml" | head -1 | awk '{print $2}')"
WZ="${1:-${PROFILE_WZ:-${TELEOP_TURN:-0.5}}}"
DURATION="${2:-5}"
RATE="${3:-20}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: chassis not running. Start T1: ${SCRIPT_DIR}/run_chassis.sh"
  exit 1
fi

if ! pgrep -f 'cmd_vel_smoother.py' >/dev/null; then
  echo "WARN: cmd_vel smoother not running — publishing directly to /cmd_vel"
  echo "  For mapping stack, start T4a: ${SCRIPT_DIR}/run_cmd_vel_smoother.sh &"
fi

echo "=== Smooth turn test ==="
echo "  Publishing angular.z=${WZ} at ${RATE} Hz for ${DURATION}s"
echo "  Clear area required. Watch /odom yaw in RViz (Fixed Frame=odom)."
echo ""

python3 - <<PY &
import math, time, rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

class YawMonitor(Node):
    def __init__(self):
        super().__init__('yaw_monitor')
        self.y0 = None
        self.samples = []
        self.create_subscription(Odometry, '/odom', self._cb, 10)
    def _cb(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.y0 is None:
            self.y0 = yaw
        self.samples.append((t, yaw - self.y0))

rclpy.init()
node = YawMonitor()
end = time.time() + ${DURATION} + 1.0
while time.time() < end and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
samples = node.samples
node.destroy_node()
rclpy.shutdown()

if len(samples) < 5:
    print('FAIL: insufficient /odom samples')
else:
    total = math.degrees(samples[-1][1] - samples[0][1])
    gaps = [samples[i][1]-samples[i-1][1] for i in range(1, len(samples))]
    max_gap = max(abs(g) for g in gaps)
    print(f'  odom yaw change: {total:+.1f} deg over {${DURATION}}s')
    print(f'  max step between samples: {math.degrees(max_gap):.2f} deg')
    if max_gap > 0.15:
        print('RESULT: STUTTER likely — raise min_wz_out in config/mapping_motion_profile.yaml (sync smoother + driver)')
    else:
        print('RESULT: rotation looks continuous at this angular rate')
PY
MON_PID=$!

ros2 topic pub /cmd_vel_teleop geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${WZ}}}" \
  -r "${RATE}" &
PUB_PID=$!

sleep "${DURATION}"
kill "${PUB_PID}" 2>/dev/null || true
ros2 topic pub /cmd_vel_teleop geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --once

wait "${MON_PID}" 2>/dev/null || true

echo ""
echo "If smooth here but jerky with keyboard, use run_teleop_mapping.sh (latch teleop + smoother)."
