#!/usr/bin/env bash
# Auto-detect C30D chassis vs YDLIDAR serial ports and write car_ports.env.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAR_PORTS_ENV="${CAR_PORTS_ENV:-/root/workspace/config/car_ports.env}"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/source_car_ports.sh" 2>/dev/null || true

python3 << PY
import glob
import os
import struct
import subprocess
import sys
import time

import serial

FRAME_HEADER = 0x7B
FRAME_TAIL = 0x7D
RECV_SIZE = 24
ENV_PATH = os.environ.get("CAR_PORTS_ENV", "/root/workspace/config/car_ports.env")


def build_cmd(vx_mm=100):
    tx = bytearray(11)
    tx[0] = FRAME_HEADER
    for val, idx in ((vx_mm, 3), (0, 5), (0, 7)):
        b = struct.pack(">h", val)
        tx[idx], tx[idx + 1] = b[0], b[1]
    tx[9] = 0
    for i in range(9):
        tx[9] ^= tx[i]
    tx[10] = FRAME_TAIL
    return bytes(tx)


def port_in_use(port: str) -> bool:
    try:
        r = subprocess.run(["fuser", port], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return r.returncode == 0
    except Exception:
        return False


def discover_ports():
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    seen_real = {}
    for port in candidates:
        if not os.path.exists(port):
            continue
        real = os.path.realpath(port)
        if real not in seen_real:
            seen_real[real] = port
    return list(seen_real.values())


def score_wheeltec(port: str) -> int:
    try:
        ser = serial.Serial(port, 115200, timeout=0.05)
    except Exception:
        return -1
    ser.reset_input_buffer()
    cmd = build_cmd(100)
    buf = bytearray()
    for _ in range(80):
        ser.write(cmd)
        chunk = ser.read(512)
        if chunk:
            buf.extend(chunk)
        time.sleep(0.02)
    ser.write(build_cmd(0))
    ser.close()
    data = bytes(buf)
    valid = 0
    for i in range(len(data) - RECV_SIZE + 1):
        f = data[i : i + RECV_SIZE]
        if f[0] == FRAME_HEADER and f[23] == FRAME_TAIL:
            chk = 0
            for b in f[:22]:
                chk ^= b
            if chk == f[22]:
                valid += 1
    return valid


def score_lidar(port: str) -> int:
    try:
        ser = serial.Serial(port, 115200, timeout=0.5)
    except Exception:
        return -1
    ser.reset_input_buffer()
    time.sleep(0.3)
    data = ser.read(4096)
    ser.close()
    if len(data) < 2:
        return 0
    return sum(1 for i in range(len(data) - 1) if data[i] == 0xAA and data[i + 1] == 0x55)


ports = discover_ports()
if not ports:
    print("ERROR: No /dev/ttyACM* or /dev/ttyUSB* devices found.")
    print("  Re-plug USB cables and retry.")
    sys.exit(1)

busy = [p for p in ports if port_in_use(p)]
if busy:
    print("ERROR: Serial port(s) in use. Stop car nodes first:")
    print("  /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/stop_car.sh")
    for p in busy:
        print(f"  busy: {p}")
    sys.exit(1)

results = {port: (score_wheeltec(port), score_lidar(port)) for port in ports}

print("=== USB port auto-detect ===")
for port, (w, l) in results.items():
    if w < 0 and l < 0:
        print(f"{port}: not present")
    else:
        print(f"{port}: wheeltec_valid_frames={w}, lidar_aa55_headers={l}")

best_chassis = max(results, key=lambda p: results[p][0])
best_lidar = max(results, key=lambda p: results[p][1])
chassis_score = results[best_chassis][0]
lidar_score = results[best_lidar][1]

if chassis_score <= 0:
    print("\nERROR: No chassis 0x7B protocol found on any port.")
    sys.exit(1)
if lidar_score <= 0:
    print("\nERROR: No lidar AA55 stream found on any port.")
    sys.exit(1)
if best_chassis == best_lidar:
    print(f"\nERROR: Chassis and lidar resolved to same port: {best_chassis}")
    sys.exit(1)

print(f"\nRecommend CHASSIS port: {best_chassis} (score={chassis_score})")
print(f"Recommend LIDAR port:   {best_lidar} (score={lidar_score})")

os.makedirs(os.path.dirname(ENV_PATH), exist_ok=True)
with open(ENV_PATH, "w", encoding="utf-8") as f:
    f.write(f"CHASSIS_PORT={best_chassis}\n")
    f.write(f"LIDAR_PORT={best_lidar}\n")

print(f"\nWrote {ENV_PATH}")
print("\nNext:")
print("  /root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts/start_mapping.sh")
PY
