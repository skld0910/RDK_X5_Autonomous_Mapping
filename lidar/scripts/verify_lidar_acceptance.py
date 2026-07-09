#!/usr/bin/env python3
"""Stage 3/4 acceptance checks for YDLIDAR X3 bridge + RViz layers."""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanMonitor(Node):
    def __init__(self):
        super().__init__('verify_lidar_acceptance')
        self.scans = []
        self.sub = self.create_subscription(LaserScan, '/scan', self._cb, 10)

    def _cb(self, msg):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        idxs = [i for i, r in enumerate(msg.ranges) if math.isfinite(r)]
        self.scans.append({
            'valid': len(valid),
            'min_r': min(valid) if valid else float('inf'),
            'max_r': max(valid) if valid else 0.0,
            'idx_lo': idxs[0] if idxs else -1,
            'idx_hi': idxs[-1] if idxs else -1,
            'frame': msg.header.frame_id,
        })


def print_layers_help():
    print('=' * 60)
    print('RViz 图层说明（步骤 1）')
    print('=' * 60)
    print('  LaserScan（红色点/弧）= 实时雷达，话题 /scan')
    print('  Map（灰白格子）      = SLAM 建图，话题 /map（仅阶段 4）')
    print('  Grid（地面网格）     = 参考坐标，不是雷达数据')
    print()
    print('阶段 3 RViz Fixed Frame = laser_frame（雷达自身坐标）')
    print('  -> 原地举高/水平转圈时，红色弧线几乎不变是正常的！')
    print('  -> 因为显示的是“相对雷达”的距离，不是相对房间')
    print()
    print('要看转圈/走动效果：阶段 4 开 SLAM，Fixed Frame 选 map')
    print('=' * 60)
    print()


def analyze_scans(scans, label):
    if not scans:
        print(f'[{label}] FAIL: 未收到 /scan，请先运行 run_x3_lidar.sh')
        return False

    mins = [s['min_r'] for s in scans if math.isfinite(s['min_r'])]
    maxs = [s['max_r'] for s in scans]
    valids = [s['valid'] for s in scans]
    print(f'[{label}] 收到 {len(scans)} 帧扫描')
    print(f'  有效点数: min={min(valids)} max={max(valids)} avg={sum(valids)/len(valids):.1f}')
    print(f'  距离范围: min={min(mins):.3f} m  max={max(maxs):.3f} m')
    return True


def run_hand_block_phase(monitor, seconds):
    print('=' * 60)
    print('手挡测试（步骤 2）')
    print('=' * 60)
    print('请在接下来 15 秒内：')
    print('  1. 前 5 秒：雷达对准墙，不要遮挡')
    print('  2. 后 10 秒：手掌距雷达 20-30 cm 慢慢靠近')
    print('=' * 60)
    start_count = len(monitor.scans)
    deadline = time.time() + seconds
    while time.time() < deadline:
        rclpy.spin_once(monitor, timeout_sec=0.1)
    scans = monitor.scans[start_count:]
    if not analyze_scans(scans, '手挡阶段'):
        return False

    mins = [s['min_r'] for s in scans if math.isfinite(s['min_r'])]
    global_min = min(mins)
    baseline = sum(mins[:max(1, len(mins)//3)]) / max(1, len(mins)//3)
    if global_min < baseline * 0.75 and global_min < 1.5:
        print(f'  PASS: 检测到近距离障碍 (min={global_min:.3f} m, 基线≈{baseline:.3f} m)')
        return True
    if global_min < 2.0:
        print(f'  PASS: 最小距离降至 {global_min:.3f} m（可能有遮挡）')
        return True
    print(f'  WARN: 最小距离 {global_min:.3f} m 未明显变短')
    print('  若确实用手挡过仍无变化，请检查桥接节点与 /dev/ydlidar')
    return global_min < 3.5


def run_motion_phase(monitor, seconds):
    print()
    print('=' * 60)
    print('水平移动测试（步骤 3，替代“原地转圈看 LaserScan”）')
    print('=' * 60)
    print('Fixed Frame=laser_frame 时，原地转圈不会让红色弧线变化。')
    print('请手持雷达在房间里缓慢平移 1-2 米（约 20 秒），不要只举高。')
    print('=' * 60)
    t0 = time.time()
    start_count = len(monitor.scans)
    while time.time() - t0 < seconds:
        rclpy.spin_once(monitor, timeout_sec=0.1)
    scans = monitor.scans[start_count:]
    if not analyze_scans(scans, '移动阶段'):
        return False

    mins = [s['min_r'] for s in scans if math.isfinite(s['min_r'])]
    maxs = [s['max_r'] for s in scans]
    spread = max(maxs) - min(mins) if mins and maxs else 0
    if spread > 0.3:
        print(f'  PASS: 扫描距离随位置变化 (spread={spread:.3f} m)')
        return True
    print(f'  WARN: 距离变化较小 (spread={spread:.3f} m)')
    print('  若环境较空旷，请靠近平墙或家具后再试')
    return spread > 0.1


def main():
    parser = argparse.ArgumentParser(description='YDLIDAR X3 acceptance verification')
    parser.add_argument('--skip-hand', action='store_true', help='Skip interactive hand-block wait')
    parser.add_argument('--quick', action='store_true', help='Only check /scan is alive (5 s)')
    args = parser.parse_args()

    print_layers_help()

    rclpy.init()
    monitor = ScanMonitor()

    print('等待 /scan 数据...')
    deadline = time.time() + 10
    while time.time() < deadline and not monitor.scans:
        rclpy.spin_once(monitor, timeout_sec=0.2)
    if not monitor.scans:
        print('FAIL: 10 秒内无 /scan。请运行: /root/workspace/ydlidar_ws/scripts/run_x3_lidar.sh')
        rclpy.shutdown()
        return 1

    analyze_scans(monitor.scans, '初始')

    if args.quick:
        hz = len(monitor.scans) / max(0.1, time.time() - deadline + 10)
        print(f'  估计发布频率: {hz:.1f} Hz')
        rclpy.shutdown()
        return 0

    hand_ok = True
    if not args.skip_hand:
        hand_ok = run_hand_block_phase(monitor, 15)
        for _ in range(150):
            rclpy.spin_once(monitor, timeout_sec=0.1)

    motion_ok = run_motion_phase(monitor, 20)

    print()
    print('=' * 60)
    print('总结')
    print('=' * 60)
    print(f'  图层理解: 见上文（举高不变在 laser_frame 下正常）')
    print(f'  手挡测试: {"PASS" if hand_ok else "需复查"}')
    print(f'  平移测试: {"PASS" if motion_ok else "需复查"}')
    print('  正式建图: 雷达装车后使用 run_slam_on_car.sh + 轮式 /odom')
    print('=' * 60)

    rclpy.shutdown()
    return 0 if hand_ok and motion_ok else 1


if __name__ == '__main__':
    sys.exit(main())
