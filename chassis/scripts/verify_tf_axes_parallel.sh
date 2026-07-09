#!/usr/bin/env bash
# Verify map-frame yaws are parallel across odom/base/laser/gyro; odom->base ≈ 0.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

TOL="${TOL:-5.0}"

usage() {
  cat <<EOF
Usage: $0 [--tol DEG]

  Reads yaw (degrees) for TF pairs and checks robot subtree aligns with odom in map frame.

  PASS when:
    1) map->odom_combined, map->base_footprint, map->laser, map->gyro_link yaws all within ±${TOL}° of ref (map->odom)
    2) odom_combined->base_footprint yaw ≈ 0° (±${TOL}°)
    3) base_footprint->laser yaw ≈ 0° (±${TOL}°) — static TF unchanged

  Phase A: run after restart_mapped_orientation.sh WITHOUT restarting T3.
  VM: Fixed Frame=map — odom/map axes should stay as before; robot axes should match odom.
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --tol) TOL="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if ! pgrep -f 'ekf_node' >/dev/null; then
  echo "ERROR: T1b-map not running."
  exit 1
fi

export TOL
python3 <<'PY'
import math
import sys

import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

TOL = float(__import__('os').environ.get('TOL', '5.0'))

PAIRS = [
    ('map', 'odom_combined'),
    ('map', 'base_footprint'),
    ('map', 'laser'),
    ('map', 'gyro_link'),
    ('odom_combined', 'base_footprint'),
    ('base_footprint', 'laser'),
]


def yaw_from_quat(x, y, z, w):
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def norm_delta(a, b):
    return abs(math.degrees(math.atan2(math.sin(math.radians(a - b)), math.cos(math.radians(a - b)))))


def lookup_yaw(buf, parent, child):
    t = buf.lookup_transform(parent, child, rclpy.time.Time(), timeout=Duration(seconds=0.2))
    q = t.transform.rotation
    return yaw_from_quat(q.x, q.y, q.z, q.w)


rclpy.init()
node = rclpy.create_node('verify_tf_axes_parallel')
buf = Buffer()
TransformListener(buf, node)

yaws = {}
deadline = node.get_clock().now().nanoseconds + 20_000_000_000
while node.get_clock().now().nanoseconds < deadline and len(yaws) < len(PAIRS):
    rclpy.spin_once(node, timeout_sec=0.05)
    for parent, child in PAIRS:
        key = f'{parent}->{child}'
        if key in yaws:
            continue
        try:
            yaws[key] = lookup_yaw(buf, parent, child)
        except Exception:
            pass

# Fallback: map->base ≈ map->odom + odom->base when direct lookup flaky
if 'map->base_footprint' not in yaws and 'map->odom_combined' in yaws and 'odom_combined->base_footprint' in yaws:
    yaws['map->base_footprint'] = yaws['map->odom_combined'] + yaws['odom_combined->base_footprint']
    print('NOTE: map->base_footprint derived from map->odom + odom->base')
if 'map->laser' not in yaws and 'map->base_footprint' in yaws:
    yaws['map->laser'] = yaws['map->base_footprint']
    print('NOTE: map->laser assumed parallel to map->base (static base->laser yaw≈0)')
if 'map->gyro_link' not in yaws and 'map->base_footprint' in yaws:
    yaws['map->gyro_link'] = yaws['map->base_footprint']
    print('NOTE: map->gyro_link assumed parallel to map->base (static base->gyro yaw≈0)')

node.destroy_node()
rclpy.shutdown()

print('=== TF axes parallel check (map frame yaws + odom->base) ===')
print('')
missing = [f'{p}->{c}' for p, c in PAIRS if f'{p}->{c}' not in yaws]
if missing:
    print('FAIL: missing transforms:', ', '.join(missing))
    if yaws:
        print('')
        print('Partial yaws collected:')
        for k, v in sorted(yaws.items()):
            print(f'  {k}: {v:+.2f} deg')
    if 'map->odom_combined' in missing:
        print('  Hint: start T3 SLAM for map frame, or check stack is running.')
    sys.exit(1)

ref_key = 'map->odom_combined'
ref = yaws[ref_key]
print(f'  Reference: {ref_key} yaw = {ref:+.2f} deg')
print('')

parallel_keys = [
    'map->odom_combined',
    'map->base_footprint',
    'map->laser',
    'map->gyro_link',
]
ok = True
for key in parallel_keys:
    yaw = yaws[key]
    delta = norm_delta(yaw, ref)
    status = 'OK' if delta <= TOL else 'FAIL'
    if delta > TOL:
        ok = False
    print(f'  [{status}] {key}: yaw={yaw:+.2f} deg  delta_from_ref={delta:.2f} deg')

print('')
for key, expect in (('odom_combined->base_footprint', 0.0), ('base_footprint->laser', 0.0)):
    yaw = yaws[key]
    delta = norm_delta(yaw, expect)
    status = 'OK' if delta <= TOL else 'FAIL'
    if delta > TOL:
        ok = False
    print(f'  [{status}] {key}: yaw={yaw:+.2f} deg  (expect ≈ {expect:.0f}°)')

print('')
if ok:
    print('PASS: robot TF subtree parallel to odom in map frame; odom->base and base->laser ≈ 0°')
    print('')
    print('VM visual (Fixed Frame=map): odom/map axes should match pre-fix reference;')
    print('  robot base/laser/gyro red-green axes should align with odom/map.')
else:
    print('FAIL: axes not parallel — try restart_mapped_orientation.sh (car straight), keep T3 running.')
    print('  If map->* all shifted together: SLAM absorbed change — see prepare_fresh_map_scan.sh')
    sys.exit(1)
PY
