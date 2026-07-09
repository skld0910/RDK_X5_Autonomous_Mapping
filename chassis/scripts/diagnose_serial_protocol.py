#!/usr/bin/env python3
"""Diagnose C30D serial protocol: look for 0x7B/0x7D frames vs 0xAA/0x55 streams."""

from __future__ import annotations

import struct
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/wheeltec_controller"
BAUD = 115200
FRAME_HEADER = 0x7B
FRAME_TAIL = 0x7D
RECV_SIZE = 24


def build_cmd(vx_mm: int = 0, vy_mm: int = 0, wz_mm: int = 0) -> bytes:
    tx = bytearray(11)
    tx[0] = FRAME_HEADER
    tx[1] = 0
    tx[2] = 0
    for val, idx in ((vx_mm, 3), (vy_mm, 5), (wz_mm, 7)):
        b = struct.pack(">h", max(-32768, min(32767, val)))
        tx[idx], tx[idx + 1] = b[0], b[1]
    tx[9] = 0
    for i in range(9):
        tx[9] ^= tx[i]
    tx[10] = FRAME_TAIL
    return bytes(tx)


def find_7b_frames(data: bytes) -> list[bytes]:
    frames = []
    i = 0
    while i <= len(data) - RECV_SIZE:
        if data[i] == FRAME_HEADER and data[i + RECV_SIZE - 1] == FRAME_TAIL:
            frames.append(data[i : i + RECV_SIZE])
            i += RECV_SIZE
        else:
            i += 1
    return frames


def xor_ok(frame: bytes) -> bool:
    if len(frame) != RECV_SIZE:
        return False
    chk = 0
    for b in frame[:22]:
        chk ^= b
    return chk == frame[22]


def main() -> None:
    ser = serial.Serial(PORT, BAUD, timeout=0.05)
    ser.reset_input_buffer()
    cmd = build_cmd(100, 0, 0)
    print(f"Port: {PORT} @ {BAUD}")
    print(f"TX cmd frame: {cmd.hex()}")

    collected = bytearray()
    for _ in range(150):
        ser.write(cmd)
        chunk = ser.read(512)
        if chunk:
            collected.extend(chunk)
        time.sleep(0.02)

    stop = build_cmd(0, 0, 0)
    for _ in range(10):
        ser.write(stop)
    ser.close()

    data = bytes(collected)
    print(f"\nTotal RX bytes: {len(data)}")
    if not data:
        print("FAIL: No data received from C30D")
        return

    print(f"First 64 bytes hex: {data[:64].hex()}")
    print(f"Starts with AA55: {data[:2] == bytes([0xAA, 0x55])}")
    print(f"Count 0x7B bytes: {data.count(FRAME_HEADER)}")
    print(f"Count 0x7D bytes: {data.count(FRAME_TAIL)}")

    frames = find_7b_frames(data)
    valid = [f for f in frames if xor_ok(f)]
    print(f"\nCandidate 0x7B/0x7D 24-byte frames: {len(frames)}")
    print(f"Checksum-valid frames: {len(valid)}")
    if valid:
        print(f"First valid frame hex: {valid[0].hex()}")
        print("PASS: C30D responds with expected 0x7B protocol")
    else:
        print("FAIL: No valid 0x7B/0x7D feedback frames — protocol mismatch likely")


if __name__ == "__main__":
    main()
