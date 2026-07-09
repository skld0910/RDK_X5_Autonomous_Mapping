#!/usr/bin/env bash
# Face-wall check: /scan in base_footprint should align with physical wall ahead.
# Tune URDF laser_joint yaw (not IMU_YAW_OFFSET) if this fails.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

usage() {
  cat <<EOF
Usage: $0

  Park car facing a flat wall (~1–2 m). Checks that /scan points lie mostly
  ahead (+X in base_footprint), not sideways or behind.

  RViz (VM): Fixed Frame=base_footprint, add LaserScan /scan (Best Effort).
  Red dots should sit on the wall in front of the car.

  If FAIL: edit mini_4wd_robot.urdf laser_joint rpy yaw, colcon build, restart T1.
EOF
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  "") ;;
  *) echo "Unknown option: $1"; usage; exit 1 ;;
esac

if ! pgrep -f 'ydlidar_ros2_driver_node' >/dev/null; then
  echo "ERROR: T2 lidar not running."
  exit 1
fi

python3 <<'PY'
import math
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

node = rclpy.create_node('verify_wall_scan_alignment')
samples = []

def cb(msg: LaserScan) -> None:
    n = len(msg.ranges)
    if n == 0:
        return
    step = max(1, n // 60)
    for i in range(0, n, step):
        r = msg.ranges[i]
        if not (msg.range_min < r < msg.range_max):
            continue
        ang = msg.angle_min + i * msg.angle_increment
        x = r * math.cos(ang)
        y = r * math.sin(ang)
        samples.append((x, y))

sub = node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
deadline = node.get_clock().now().nanoseconds + 4_000_000_000
while node.get_clock().now().nanoseconds < deadline and len(samples) < 40:
    rclpy.spin_once(node, timeout_sec=0.2)

node.destroy_node()
rclpy.shutdown()

if len(samples) < 20:
    print('FAIL: not enough /scan samples — check lidar and Fixed Frame=base_footprint in RViz')
    sys.exit(1)

xs = [s[0] for s in samples]
ys = [s[1] for s in samples]
mean_x = sum(xs) / len(xs)
mean_y = sum(ys) / len(ys)
ahead = sum(1 for x, _ in samples if x > 0.3)
behind = sum(1 for x, _ in samples if x < -0.3)

ahead_frac = ahead / len(samples)
print(f'  scan samples: {len(samples)}')
print(f'  mean point in base_footprint: x={mean_x:.2f} m  y={mean_y:.2f} m')
print(f'  fraction with x>0.3 m (ahead): {ahead_frac:.0%}')

if mean_x > 0.5 and ahead_frac >= 0.5:
    print('PASS: scan points mostly ahead — URDF laser mount likely OK')
    sys.exit(0)

print('FAIL: scan not aligned with wall ahead')
print('  Tune: ros2_ws/src/wheeltec_c30d_driver/urdf/mini_4wd_robot.urdf laser_joint rpy')
print('  Do NOT use IMU_YAW_OFFSET or LASER_YAW env for this')
sys.exit(1)
PY
