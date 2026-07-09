#!/usr/bin/env bash
# Send a raw forward-speed frame to C30D (bypass ROS). Watch OLED: ROS should become ~100.
set -euo pipefail

PORT="${1:-/dev/wheeltec_controller}"
SPEED_MMS="${2:-100}"   # 0.1 m/s = 100 mm/s
DURATION_SEC="${3:-3}"

python3 - "$PORT" "$SPEED_MMS" "$DURATION_SEC" <<'PY'
import struct
import sys
import time

import serial

port = sys.argv[1]
speed = int(sys.argv[2])
duration = float(sys.argv[3])

FRAME_HEADER = 0x7B
FRAME_TAIL = 0x7D


def build_frame(vx_mm: int, vy_mm: int = 0, wz_mm: int = 0) -> bytes:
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


def main() -> None:
    ser = serial.Serial(port, 115200, timeout=0.05)
    forward = build_frame(speed)
    stop = build_frame(0)
    print(f"Probing {port} @ 115200, vx={speed} mm/s for {duration}s")
    print(f"Forward frame: {forward.hex()}")
    end = time.time() + duration
    try:
        while time.time() < end:
            ser.write(forward)
            time.sleep(0.02)
    finally:
        for _ in range(10):
            ser.write(stop)
        ser.close()
    print("Stop frames sent. Check OLED: ROS should have been non-zero during probe.")


if __name__ == "__main__":
    main()
PY
