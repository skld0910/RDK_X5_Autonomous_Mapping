#!/usr/bin/env python3
"""Latch mapping teleop: one keypress keeps motion until k; republish at 20 Hz."""

from __future__ import annotations

import sys
import threading

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty

MSG = """
Mapping latch teleop (press once, runs until k)
-------------------------------------------
   u    i    o
   j    k    l
   m    ,    .

  j/l  : latch turn left/right (until k)
  i/,  : latch forward/back
  u/o/m/. : latch arc turns
  k    : STOP (clear all motion)

q/z : speed +/- 10%   e/c : turn +/- 10%
Ctrl+C to quit
"""

MOVE_BINDINGS = {
    'i': (1, 0, 0, 0),
    'o': (1, 0, 0, -1),
    'j': (0, 0, 0, 1),
    'l': (0, 0, 0, -1),
    'u': (1, 0, 0, 1),
    ',': (-1, 0, 0, 0),
    '.': (-1, 0, 0, 1),
    'm': (-1, 0, 0, -1),
}

SPEED_BINDINGS = {
    'q': (1.1, 1.1),
    'z': (0.9, 0.9),
    'e': (1.0, 1.1),
    'c': (1.0, 0.9),
}

LABELS = {
    'j': 'turning LEFT',
    'l': 'turning RIGHT',
    'i': 'forward',
    ',': 'backward',
    'u': 'arc forward-left',
    'o': 'arc forward-right',
    '.': 'arc back-left',
    'm': 'arc back-right',
}


def get_key(settings) -> str:
    if sys.platform == 'win32':
        return msvcrt.getwch()
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def save_terminal_settings():
    if sys.platform == 'win32':
        return None
    return termios.tcgetattr(sys.stdin)


def restore_terminal_settings(old_settings) -> None:
    if sys.platform == 'win32' or old_settings is None:
        return
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


class MappingTeleopLatch(Node):
    def __init__(self) -> None:
        super().__init__('mapping_teleop_latch')
        self.declare_parameter('output_topic', 'cmd_vel_teleop')
        self.declare_parameter('publish_hz', 20.0)
        self.declare_parameter('linear_speed', 0.08)
        self.declare_parameter('angular_speed', 0.22)

        out_topic = self.get_parameter('output_topic').value
        hz = float(self.get_parameter('publish_hz').value)
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)

        self.vx = 0.0
        self.wz = 0.0
        self._lock = threading.Lock()

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_timer(1.0 / hz, self._publish)
        self.get_logger().info(
            f'Latch teleop -> {out_topic} @ {hz:.0f} Hz '
            f'(linear={self.linear_speed}, angular={self.angular_speed})'
        )

    def set_motion(self, vx: float, wz: float, label: str = '') -> None:
        with self._lock:
            self.vx = vx
            self.wz = wz
        if label:
            self.get_logger().info(f'[LATCH] {label} — press k to stop')
        else:
            self.get_logger().info('[LATCH] STOP')

    def adjust_speed(self, linear_factor: float, angular_factor: float) -> None:
        with self._lock:
            self.linear_speed *= linear_factor
            self.angular_speed *= angular_factor
            if self.vx != 0.0 or self.wz != 0.0:
                sign_vx = 1.0 if self.vx >= 0 else -1.0
                sign_wz = 1.0 if self.wz >= 0 else -1.0
                if self.vx != 0.0:
                    self.vx = sign_vx * self.linear_speed
                if self.wz != 0.0:
                    self.wz = sign_wz * self.angular_speed
        self.get_logger().info(
            f'Speeds: linear={self.linear_speed:.3f} angular={self.angular_speed:.3f}'
        )

    def _publish(self) -> None:
        with self._lock:
            vx, wz = self.vx, self.wz
        msg = Twist()
        msg.linear.x = vx
        msg.angular.z = wz
        self.pub.publish(msg)


def keyboard_loop(node: MappingTeleopLatch, settings) -> None:
    print(MSG)
    print(f'linear={node.linear_speed:.2f} m/s  angular={node.angular_speed:.2f} rad/s')
    try:
        while rclpy.ok():
            key = get_key(settings)
            if key in MOVE_BINDINGS:
                x, _y, _z, th = MOVE_BINDINGS[key]
                vx = x * node.linear_speed
                wz = th * node.angular_speed
                node.set_motion(vx, wz, LABELS.get(key, key))
            elif key in SPEED_BINDINGS:
                lf, af = SPEED_BINDINGS[key]
                node.adjust_speed(lf, af)
            elif key == 'k':
                node.set_motion(0.0, 0.0)
            elif key == '\x03':
                break
            else:
                node.set_motion(0.0, 0.0)
    finally:
        node.set_motion(0.0, 0.0)


def main() -> None:
    settings = save_terminal_settings()
    rclpy.init()
    node = MappingTeleopLatch()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        keyboard_loop(node, settings)
    finally:
        node.set_motion(0.0, 0.0)
        rclpy.shutdown()
        spinner.join(timeout=2.0)
        restore_terminal_settings(settings)


if __name__ == '__main__':
    main()
