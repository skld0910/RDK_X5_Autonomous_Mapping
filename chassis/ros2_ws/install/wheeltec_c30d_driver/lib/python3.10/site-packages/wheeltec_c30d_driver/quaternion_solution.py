"""Mahony AHRS attitude filter — port of Wheeltec Quaternion_Solution.cpp (20 Hz)."""

from __future__ import annotations

import math
from dataclasses import dataclass

SAMPLING_FREQ = 20.0  # Must match STM32 data_task (20 Hz) and WHEELTEC Quaternion_Solution.cpp
TWO_KP = 1.0
TWO_KI = 0.0


def _inv_sqrt(number: float) -> float:
    if number <= 0.0:
        return 0.0
    return 1.0 / math.sqrt(number)


@dataclass
class QuaternionState:
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    integral_fb_x: float = 0.0
    integral_fb_y: float = 0.0
    integral_fb_z: float = 0.0


def quaternion_solution(
    gx: float,
    gy: float,
    gz: float,
    ax: float,
    ay: float,
    az: float,
    state: QuaternionState | None = None,
    dt: float | None = None,
) -> QuaternionState:
    """Fuse gyro + accel into orientation quaternion (w, x, y, z)."""
    if state is None:
        state = QuaternionState()

    sample_dt = dt if dt is not None and dt > 0.0 else (1.0 / SAMPLING_FREQ)

    q0, q1, q2, q3 = state.w, state.x, state.y, state.z
    integral_fb_x = state.integral_fb_x
    integral_fb_y = state.integral_fb_y
    integral_fb_z = state.integral_fb_z

    if not (ax == 0.0 and ay == 0.0 and az == 0.0):
        recip_norm = _inv_sqrt(ax * ax + ay * ay + az * az)
        ax *= recip_norm
        ay *= recip_norm
        az *= recip_norm

        half_vx = q1 * q3 - q0 * q2
        half_vy = q0 * q1 + q2 * q3
        half_vz = q0 * q0 - 0.5 + q3 * q3

        half_ex = ay * half_vz - az * half_vy
        half_ey = az * half_vx - ax * half_vz
        half_ez = ax * half_vy - ay * half_vx

        if TWO_KI > 0.0:
            integral_fb_x += TWO_KI * half_ex * sample_dt
            integral_fb_y += TWO_KI * half_ey * sample_dt
            integral_fb_z += TWO_KI * half_ez * sample_dt
            gx += integral_fb_x
            gy += integral_fb_y
            gz += integral_fb_z
        else:
            integral_fb_x = 0.0
            integral_fb_y = 0.0
            integral_fb_z = 0.0

        gx += TWO_KP * half_ex
        gy += TWO_KP * half_ey
        gz += TWO_KP * half_ez

    half_dt = 0.5 * sample_dt
    gx *= half_dt
    gy *= half_dt
    gz *= half_dt

    qa, qb, qc = q0, q1, q2
    q0 += -qb * gx - qc * gy - q3 * gz
    q1 += qa * gx + qc * gz - q3 * gy
    q2 += qa * gy - qb * gz + q3 * gx
    q3 += qa * gz + qb * gy - qc * gx

    recip_norm = _inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    q0 *= recip_norm
    q1 *= recip_norm
    q2 *= recip_norm
    q3 *= recip_norm

    state.w = q0
    state.x = q1
    state.y = q2
    state.z = q3
    state.integral_fb_x = integral_fb_x
    state.integral_fb_y = integral_fb_y
    state.integral_fb_z = integral_fb_z
    return state
