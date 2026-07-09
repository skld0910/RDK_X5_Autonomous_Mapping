#!/usr/bin/env bash
# Phase-5 (optional): IMU gyro bias sampling + wheel/IMU scale hints.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"

SAMPLES="${1:-50}"
INTERVAL="${2:-0.1}"

echo "=== IMU gyro bias sampler (stationary, ${SAMPLES} samples) ==="
echo "Keep robot still on flat ground."
echo ""

if ! pgrep -f 'c30d_driver_node' >/dev/null; then
  echo "ERROR: start T1 first: ${SCRIPT_DIR}/run_chassis.sh --no-tf"
  exit 1
fi

python3 <<PY
import statistics
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class GyroSampler(Node):
    def __init__(self):
        super().__init__('gyro_bias_sampler')
        self.gz = []
        self.create_subscription(Imu, 'imu', self.cb, 10)

    def cb(self, msg):
        self.gz.append(msg.angular_velocity.z)

def main():
    rclpy.init()
    node = GyroSampler()
    deadline = time.time() + ${SAMPLES} * ${INTERVAL} + 2.0
    while time.time() < deadline and len(node.gz) < ${SAMPLES}:
        rclpy.spin_once(node, timeout_sec=0.2)
    rclpy.shutdown()
    if len(node.gz) < 10:
        print('FAIL: not enough /imu samples')
        raise SystemExit(1)
    mean = statistics.mean(node.gz)
    stdev = statistics.pstdev(node.gz)
    print(f'gz mean (bias estimate): {mean:.6f} rad/s')
    print(f'gz stdev: {stdev:.6f} rad/s')
    if abs(mean) > 0.02:
        print('WARN: bias > 0.02 rad/s — consider firmware calibration or subtract in fusion')
    else:
        print('OK: bias within typical range for EKF/Python fusion')
    print('')
    print('Wheel scale calibration (manual):')
    print('  1. Mark floor, drive straight 1m — compare /odom pose.x')
    print('  2. In-place 360° turn — compare fused yaw vs IMU integral')
    print('  3. See Turtlebot odom angular_scale_correction if systematic ratio error')
    print('')
    print('Alternative fusion package: https://github.com/NTques/wheel_imu_odometry')

if __name__ == '__main__':
    main()
PY
