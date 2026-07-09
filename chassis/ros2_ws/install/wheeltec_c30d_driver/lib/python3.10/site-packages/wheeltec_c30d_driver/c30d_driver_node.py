#!/usr/bin/env python3
"""Minimal WHEELTEC C30D serial driver for RDK X5 motor empty-run test.

Protocol matches official WHEELTEC STM32 firmware (11-byte TX / 24-byte RX).
Reference: L150Pro usartx.c in the open reference package.
"""

from __future__ import annotations

import math
import struct
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

from wheeltec_c30d_driver.quaternion_solution import QuaternionState, quaternion_solution

try:
    import serial
except ImportError as exc:
    raise ImportError(
        'pyserial is required. On RDK X5 run: pip3 install pyserial'
    ) from exc


FRAME_HEADER = 0x7B
FRAME_TAIL = 0x7D
SEND_SIZE = 11
RECV_SIZE = 24
GYRO_RATIO = 0.00026644
ACCEL_RATIO = 1671.84
DEFAULT_MIN_WZ_DEADBAND = 0.20
DEFAULT_GYRO_CALIB_SAMPLES = 80
DEFAULT_STATIONARY_V_THRESH = 0.02
DEFAULT_STATIONARY_WZ_THRESH = 0.02
IMU_ORIENTATION_YAW_VAR = 0.02  # ~8 deg std; avoid EKF over-trusting integrated yaw
IMU_VYAW_VAR = 6.25e-4  # (0.025 rad/s)^2


def clamp_turn_wz(wz: float, min_wz: float = DEFAULT_MIN_WZ_DEADBAND) -> float:
    """Raise small non-zero angular velocity above motor deadband."""
    if abs(wz) > 0.01 and abs(wz) < min_wz:
        return math.copysign(min_wz, wz)
    return wz


def xor_checksum(data: bytes, count: int) -> int:
    value = 0
    for i in range(count):
        value ^= data[i]
    return value & 0xFF


def speed_to_mps(high: int, low: int) -> float:
    raw = struct.unpack('>h', bytes([high & 0xFF, low & 0xFF]))[0]
    return raw / 1000.0


def build_cmd_frame(vx: float, vy: float, wz: float) -> bytes:
    tx = bytearray(SEND_SIZE)
    tx[0] = FRAME_HEADER
    tx[1] = 0
    tx[2] = 0

    def pack_mm(value: float, idx_h: int, idx_l: int) -> None:
        mm = max(-32768, min(32767, int(round(value * 1000))))
        b = struct.pack('>h', mm)
        tx[idx_h], tx[idx_l] = b[0], b[1]

    pack_mm(vx, 3, 4)
    pack_mm(vy, 5, 6)
    pack_mm(wz, 7, 8)

    tx[9] = xor_checksum(tx, 9)
    tx[10] = FRAME_TAIL
    return bytes(tx)


def parse_feedback(raw24: bytes) -> Optional[dict]:
    if len(raw24) != RECV_SIZE:
        return None
    if raw24[0] != FRAME_HEADER or raw24[23] != FRAME_TAIL:
        return None
    if xor_checksum(raw24, 22) != raw24[22]:
        return None

    vx = speed_to_mps(raw24[2], raw24[3])
    vy = speed_to_mps(raw24[4], raw24[5])
    wz = speed_to_mps(raw24[6], raw24[7])

    def imu_raw(h: int, l: int) -> int:
        return struct.unpack('>h', bytes([h & 0xFF, l & 0xFF]))[0]

    ax = imu_raw(raw24[8], raw24[9]) / ACCEL_RATIO
    ay = imu_raw(raw24[10], raw24[11]) / ACCEL_RATIO
    az = imu_raw(raw24[12], raw24[13]) / ACCEL_RATIO
    gx = imu_raw(raw24[14], raw24[15]) * GYRO_RATIO
    gy = imu_raw(raw24[16], raw24[17]) * GYRO_RATIO
    gz = imu_raw(raw24[18], raw24[19]) * GYRO_RATIO

    voltage_raw = (raw24[20] << 8) | raw24[21]
    voltage = voltage_raw / 1000.0 + (voltage_raw % 1000) * 0.001

    return {
        'vx': vx,
        'vy': vy,
        'wz': wz,
        'ax': ax,
        'ay': ay,
        'az': az,
        'gx': gx,
        'gy': gy,
        'gz': gz,
        'voltage': voltage,
    }


class C30dDriverNode(Node):
    def __init__(self) -> None:
        super().__init__('wheeltec_c30d_driver')

        self.declare_parameter('usart_port_name', '/dev/wheeltec_controller')
        self.declare_parameter('serial_baud_rate', 115200)
        self.declare_parameter('robot_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('gyro_frame_id', 'gyro_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('min_wz_deband', DEFAULT_MIN_WZ_DEADBAND)
        self.declare_parameter('gyro_calibration_samples', DEFAULT_GYRO_CALIB_SAMPLES)
        self.declare_parameter('stationary_vel_thresh', DEFAULT_STATIONARY_V_THRESH)
        self.declare_parameter('stationary_wz_thresh', DEFAULT_STATIONARY_WZ_THRESH)
        self.declare_parameter('imu_gz_sign', 1.0)

        port = self.get_parameter('usart_port_name').get_parameter_value().string_value
        baud = self.get_parameter('serial_baud_rate').get_parameter_value().integer_value
        self.robot_frame = self.get_parameter('robot_frame_id').get_parameter_value().string_value
        self.odom_frame = self.get_parameter('odom_frame_id').get_parameter_value().string_value
        self.gyro_frame = self.get_parameter('gyro_frame_id').get_parameter_value().string_value
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value
        self.min_wz_deband = float(
            self.get_parameter('min_wz_deband').get_parameter_value().double_value
        )
        self.gyro_calib_samples_target = int(
            self.get_parameter('gyro_calibration_samples').get_parameter_value().integer_value
        )
        self.stationary_vel_thresh = float(
            self.get_parameter('stationary_vel_thresh').get_parameter_value().double_value
        )
        self.stationary_wz_thresh = float(
            self.get_parameter('stationary_wz_thresh').get_parameter_value().double_value
        )
        self.imu_gz_sign = float(
            self.get_parameter('imu_gz_sign').get_parameter_value().double_value
        )
        if self.imu_gz_sign not in (-1.0, 1.0):
            self.get_logger().warn(f'imu_gz_sign={self.imu_gz_sign} not ±1, using sign only')
        self.imu_gz_sign = -1.0 if self.imu_gz_sign < 0.0 else 1.0

        self._gyro_bias = {'gx': 0.0, 'gy': 0.0, 'gz': 0.0}
        self._gyro_calibrated = False
        self._gyro_calib_gx: list[float] = []
        self._gyro_calib_gy: list[float] = []
        self._gyro_calib_gz: list[float] = []

        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_yaw = 0.0
        self.last_time = self.get_clock().now()
        self._quat_state = QuaternionState()

        self._cmd_lock = threading.Lock()
        self._latest_cmd = Twist()

        self._serial = serial.Serial(port, baud, timeout=0.05)
        self.get_logger().info(f'Opened serial port {port} @ {baud}')
        self.get_logger().info(
            f'Gyro bias calibration: keep robot still for ~'
            f'{self.gyro_calib_samples_target / 50.0:.1f}s after T1 start'
        )

        self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.voltage_pub = self.create_publisher(Float32, 'PowerVoltage', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_timer(0.02, self._control_loop)

    def _cmd_cb(self, msg: Twist) -> None:
        with self._cmd_lock:
            self._latest_cmd = msg

    def _read_frame(self) -> Optional[dict]:
        buf = self._serial.read(RECV_SIZE)
        if len(buf) < RECV_SIZE:
            return None

        header = buf.find(bytes([FRAME_HEADER]))
        if header < 0:
            return None
        if len(buf) - header < RECV_SIZE:
            extra = self._serial.read(RECV_SIZE - (len(buf) - header))
            buf = buf[header:] + extra
        else:
            buf = buf[header:header + RECV_SIZE]

        parsed = parse_feedback(buf)
        if parsed is None and len(buf) >= RECV_SIZE:
            for shift in range(1, RECV_SIZE):
                rotated = buf[shift:] + buf[:shift]
                parsed = parse_feedback(rotated)
                if parsed:
                    break
        return parsed

    def _is_stationary(self, vx: float, vy: float, wz: float) -> bool:
        return (
            abs(vx) < self.stationary_vel_thresh
            and abs(vy) < self.stationary_vel_thresh
            and abs(wz) < self.stationary_wz_thresh
        )

    def _update_gyro_bias(self, gx: float, gy: float, gz: float, vx: float, vy: float, wz: float) -> None:
        if self._gyro_calibrated:
            return
        if not self._is_stationary(vx, vy, wz):
            return
        self._gyro_calib_gx.append(gx)
        self._gyro_calib_gy.append(gy)
        self._gyro_calib_gz.append(gz)
        if len(self._gyro_calib_gz) < self.gyro_calib_samples_target:
            return
        n = len(self._gyro_calib_gz)
        self._gyro_bias['gx'] = sum(self._gyro_calib_gx) / n
        self._gyro_bias['gy'] = sum(self._gyro_calib_gy) / n
        self._gyro_bias['gz'] = sum(self._gyro_calib_gz) / n
        self._gyro_calibrated = True
        self._quat_state = QuaternionState()
        self.get_logger().info(
            f'Gyro bias calibrated (n={n}): '
            f'gx={self._gyro_bias["gx"]:.6f} gy={self._gyro_bias["gy"]:.6f} '
            f'gz={self._gyro_bias["gz"]:.6f} rad/s '
            f'({math.degrees(self._gyro_bias["gz"]):.3f} deg/s yaw)'
        )

    def _corrected_gyro(
        self, gx: float, gy: float, gz: float, vx: float, vy: float, wz: float
    ) -> tuple[float, float, float]:
        gx_c = gx - self._gyro_bias['gx']
        gy_c = gy - self._gyro_bias['gy']
        gz_c = gz - self._gyro_bias['gz']
        if (
            self._gyro_calibrated
            and self._is_stationary(vx, vy, wz)
            and abs(gz_c) < 0.03
        ):
            return 0.0, 0.0, 0.0
        return gx_c, gy_c, gz_c

    def _control_loop(self) -> None:
        with self._cmd_lock:
            cmd = self._latest_cmd

        try:
            wz = clamp_turn_wz(cmd.angular.z, self.min_wz_deband)
            self._serial.write(build_cmd_frame(cmd.linear.x, cmd.linear.y, wz))
        except serial.SerialException as exc:
            self.get_logger().error(f'Serial write failed: {exc}')
            return

        feedback = self._read_frame()
        if feedback is None:
            return

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0.0:
            dt = 0.02

        vx, vy, wz = feedback['vx'], feedback['vy'], feedback['wz']
        gx_raw, gy_raw, gz_raw = feedback['gx'], feedback['gy'], feedback['gz']
        gz_raw *= self.imu_gz_sign

        self._update_gyro_bias(gx_raw, gy_raw, gz_raw, vx, vy, wz)
        gx, gy, gz = self._corrected_gyro(gx_raw, gy_raw, gz_raw, vx, vy, wz)

        self.pos_x += (vx * math.cos(self.pos_yaw) - vy * math.sin(self.pos_yaw)) * dt
        self.pos_y += (vx * math.sin(self.pos_yaw) + vy * math.cos(self.pos_yaw)) * dt
        self.pos_yaw += wz * dt

        stamp = now.to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.robot_frame
        odom.pose.pose.position.x = self.pos_x
        odom.pose.pose.position.y = self.pos_y
        odom.pose.pose.orientation.z = math.sin(self.pos_yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.pos_yaw / 2.0)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        if self._gyro_calibrated and self._is_stationary(vx, vy, wz):
            odom.twist.twist.angular.z = 0.0
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = (
            1.0 if self._gyro_calibrated and self._is_stationary(vx, vy, wz) else 0.05
        )
        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.gyro_frame
        imu.linear_acceleration.x = feedback['ax']
        imu.linear_acceleration.y = feedback['ay']
        imu.linear_acceleration.z = feedback['az']
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz

        self._quat_state = quaternion_solution(
            gx,
            gy,
            gz,
            feedback['ax'],
            feedback['ay'],
            feedback['az'],
            self._quat_state,
            dt,
        )
        imu.orientation.w = self._quat_state.w
        imu.orientation.x = self._quat_state.x
        imu.orientation.y = self._quat_state.y
        imu.orientation.z = self._quat_state.z
        imu.orientation_covariance[0] = 1e6
        imu.orientation_covariance[4] = 1e6
        imu.orientation_covariance[8] = (
            IMU_ORIENTATION_YAW_VAR if self._gyro_calibrated else 0.5
        )
        imu.angular_velocity_covariance[0] = 1e6
        imu.angular_velocity_covariance[4] = 1e6
        imu.angular_velocity_covariance[8] = IMU_VYAW_VAR
        self.imu_pub.publish(imu)

        voltage = Float32()
        voltage.data = float(feedback['voltage'])
        self.voltage_pub.publish(voltage)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.robot_frame
            tf_msg.transform.translation.x = self.pos_x
            tf_msg.transform.translation.y = self.pos_y
            tf_msg.transform.rotation.z = math.sin(self.pos_yaw / 2.0)
            tf_msg.transform.rotation.w = math.cos(self.pos_yaw / 2.0)
            self.tf_broadcaster.sendTransform(tf_msg)

    def destroy_node(self) -> bool:
        try:
            self._serial.write(build_cmd_frame(0.0, 0.0, 0.0))
            self._serial.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = C30dDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
