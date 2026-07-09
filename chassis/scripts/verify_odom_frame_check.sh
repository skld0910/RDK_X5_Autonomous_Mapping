#!/usr/bin/env bash
# RViz odom-frame check (automated): fused yaw should rotate smoothly during in-place turn.
# Visual: RViz Fixed Frame=odom_combined — robot model should spin continuously without jumps.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DURATION="${2:-5}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults
WZ="${1:-${TELEOP_TURN:-0.5}}"

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "FAIL: T1 chassis not running."
  exit 1
fi

if ! pgrep -f 'odom_imu_fusion.py' >/dev/null && ! pgrep -f 'ekf_node' >/dev/null; then
  echo "FAIL: T1b fusion not running."
  exit 1
fi

if pgrep -f 'mapping_teleop_latch' >/dev/null; then
  echo "Pausing latch teleop for turn test..."
  pkill -f 'mapping_teleop_latch' 2>/dev/null || true
  sleep 0.5
fi

echo "=== Odom frame turn smoothness (fused yaw) ==="
echo "  RViz: Fixed Frame=odom_combined, watch robot model during this test."
echo "  Publishing wz=${WZ} for ${DURATION}s on cmd_vel_teleop..."

python3 - <<PY
import math, time, rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.node import Node

def yaw(q):
    x,y,z,w = q.x,q.y,q.z,q.w
    if w < 0: x,y,z,w = -x,-y,-z,-w
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

class Monitor(Node):
    def __init__(self, wz, duration):
        super().__init__('odom_frame_monitor')
        self.wz, self.duration = wz, duration
        self.yaws = []
        self.pub = self.create_publisher(Twist, 'cmd_vel_teleop', 10)
        self.create_subscription(Odometry, '/odom_combined', self._cb, 10)
        self.t0 = time.monotonic()
        self.create_timer(0.05, self._cmd)
    def _cb(self, msg):
        self.yaws.append((time.monotonic(), yaw(msg.pose.pose.orientation)))
    def _cmd(self):
        elapsed = time.monotonic() - self.t0
        msg = Twist()
        if elapsed < self.duration:
            msg.angular.z = self.wz
        self.pub.publish(msg)

wz = float("${WZ}")
dur = float("${DURATION}")
rclpy.init()
node = Monitor(wz, dur)
end = time.monotonic() + dur + 2.0
while time.monotonic() < end and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
node.pub.publish(Twist())
node.destroy_node()
rclpy.shutdown()

if len(node.yaws) < 5:
    print('FAIL: insufficient /odom_combined samples')
    raise SystemExit(1)

y0 = node.yaws[0][1]
steps = []
for i in range(1, len(node.yaws)):
    dy = math.atan2(math.sin(node.yaws[i][1]-node.yaws[i-1][1]), math.cos(node.yaws[i][1]-node.yaws[i-1][1]))
    steps.append(abs(dy))
total = math.atan2(math.sin(node.yaws[-1][1]-y0), math.cos(node.yaws[-1][1]-y0))
max_step = max(steps)
print(f'  fused yaw total: {math.degrees(total):+.1f} deg over {dur}s')
print(f'  max yaw step:    {math.degrees(max_step):.2f} deg between samples')
if max_step > 0.25:
    print('FAIL: large yaw jumps — check T1b fusion and /imu (quaternion sign near 180 deg)')
    raise SystemExit(1)
print('PASS: fused yaw in odom_combined frame is continuous (no large jumps)')
print('  Visual check: RViz Fixed Frame=odom_combined should show smooth rotation.')
PY
