#!/usr/bin/env bash
# Phase-0 automated: measure odom->base_footprint yaw drift while stationary (30s default).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DURATION="${1:-30}"
MAX_DRIFT_DEG="${2:-0.5}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

echo "=== Stationary yaw drift test (${DURATION}s, max ${MAX_DRIFT_DEG} deg) ==="
echo "Keep robot completely still."
echo ""

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "FAIL: T1 chassis not running."
  exit 1
fi

python3 <<PY
import math
import sys
import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(x, y, z, w):
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class YawSampler(Node):
    def __init__(self):
        super().__init__('stationary_yaw_sampler')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.yaws = []

    def sample(self, timeout_sec):
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.buffer.lookup_transform(
                    'odom_combined', 'base_footprint', rclpy.time.Time()
                )
                q = t.transform.rotation
                self.yaws.append(yaw_from_quat(q.x, q.y, q.z, q.w))
            except Exception:
                pass
        return self.yaws


def main():
    rclpy.init()
    node = YawSampler()
    duration = float("${DURATION}")
    max_deg = float("${MAX_DRIFT_DEG}")
    print(f'  Sampling TF odom_combined->base_footprint for {duration:.0f}s ...')
    yaws = node.sample(duration)
    rclpy.shutdown()
    if len(yaws) < 5:
        print('FAIL: insufficient TF samples (is T1b fusion running?)')
        sys.exit(1)
    y0 = yaws[0]
    deltas = [abs(math.atan2(math.sin(y - y0), math.cos(y - y0))) for y in yaws]
    max_delta = max(deltas)
    max_delta_deg = math.degrees(max_delta)
    print(f'  samples={len(yaws)} max_yaw_drift={max_delta_deg:.3f} deg')
    if max_delta_deg <= max_deg:
        print(f'PASS: stationary yaw drift <= {max_deg} deg')
        sys.exit(0)
    print(f'FAIL: drift {max_delta_deg:.3f} deg > {max_deg} deg')
    print('  Fix: check T1b-map EKF; optional: run_odom_fusion_mapped.sh')
    sys.exit(1)


if __name__ == '__main__':
    main()
PY
