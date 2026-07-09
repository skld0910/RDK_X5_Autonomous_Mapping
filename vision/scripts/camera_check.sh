#!/usr/bin/env bash
# 摄像头快速自检 — Sonix USB /dev/video0
set -euo pipefail

DEVICE="${CAMERA_DEVICE:-/dev/video0}"
OUT="${1:-/tmp/camera_check.jpg}"
CODE_DIR="/root/workspace/camera/embodied_competition/code"
TMP_RAW="$(mktemp /tmp/camera_cap.XXXXXX)"

cleanup() { rm -f "${TMP_RAW}"; }
trap cleanup EXIT

echo "=== 摄像头自检 ==="
lsusb | grep -iE 'camera|0c45' || echo "[WARN] 未在 lsusb 中看到 Sonix 摄像头"
v4l2-ctl -d "${DEVICE}" --list-devices 2>/dev/null | head -5 || true

if ! [ -e "${DEVICE}" ]; then
  echo "[FAIL] ${DEVICE} 不存在，请检查 USB"
  exit 1
fi

if fuser "${DEVICE}" >/dev/null 2>&1; then
  echo "[WARN] ${DEVICE} 被占用，尝试释放..."
  fuser -k "${DEVICE}" 2>/dev/null || true
  sleep 1
fi

# Sonix 默认 2560x1440 在本板易挂起，按实测顺序尝试
capture_v4l2_mjpg() {
  local w="$1" h="$2" sec="${3:-10}"
  rm -f "${TMP_RAW}"
  echo "  尝试 v4l2-ctl MJPEG ${w}x${h} (最多 ${sec}s) ..."
  if timeout "${sec}" v4l2-ctl -d "${DEVICE}" \
    --set-fmt-video="width=${w},height=${h},pixelformat=MJPG" \
    --stream-mmap --stream-count=1 --stream-to="${TMP_RAW}" 2>/dev/null \
    && [ -s "${TMP_RAW}" ]; then
    if python3 -c "import cv2; import sys; img=cv2.imread('${TMP_RAW}'); sys.exit(0 if img is not None else 1)"; then
      cp -f "${TMP_RAW}" "${OUT}"
      echo "  [OK] v4l2 MJPEG ${w}x${h}"
      return 0
    fi
  fi
  return 1
}

capture_v4l2_yuyv() {
  local w=640 h=480 sec="${1:-10}"
  rm -f "${TMP_RAW}"
  echo "  尝试 v4l2-ctl YUYV ${w}x${h} (最多 ${sec}s) ..."
  if timeout "${sec}" v4l2-ctl -d "${DEVICE}" \
    --set-fmt-video="width=${w},height=${h},pixelformat=YUYV" \
    --stream-mmap --stream-count=1 --stream-to="${TMP_RAW}" 2>/dev/null \
    && [ -s "${TMP_RAW}" ]; then
    python3 - <<PY
import cv2, numpy as np, sys
raw = open("${TMP_RAW}", "rb").read()
need = ${w} * ${h} * 2
if len(raw) < need:
    sys.exit(1)
yuyv = np.frombuffer(raw[:need], dtype=np.uint8).reshape(${h}, ${w}, 2)
bgr = cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)
cv2.imwrite("${OUT}", bgr)
PY
    echo "  [OK] v4l2 YUYV ${w}x${h}"
    return 0
  fi
  return 1
}

capture_ffmpeg() {
  local w="$1" h="$2" sec="${3:-10}"
  echo "  尝试 ffmpeg MJPEG ${w}x${h} (最多 ${sec}s) ..."
  if timeout "${sec}" ffmpeg -y -loglevel error \
    -f v4l2 -input_format mjpeg -video_size "${w}x${h}" \
    -i "${DEVICE}" -vframes 1 "${OUT}" 2>/dev/null \
    && [ -s "${OUT}" ]; then
    echo "  [OK] ffmpeg ${w}x${h}"
    return 0
  fi
  return 1
}

echo ">>> 采集一帧 ..."
CAPTURED=0
# 勿用 2560x1440 — 本板 Sonix 会超时
for attempt in \
  "v4l2_mjpg 640 480 12" \
  "v4l2_mjpg 1280 720 12" \
  "v4l2_yuyv 12" \
  "ffmpeg 640 480 12" \
  "ffmpeg 1280 720 12"; do
  read -r method args <<< "${attempt}"
  case "${method}" in
    v4l2_mjpg)
      read -r w h sec <<< "${args}"
      capture_v4l2_mjpg "${w}" "${h}" "${sec}" && CAPTURED=1 && break
      ;;
    v4l2_yuyv)
      read -r sec <<< "${args}"
      capture_v4l2_yuyv "${sec}" && CAPTURED=1 && break
      ;;
    ffmpeg)
      read -r w h sec <<< "${args}"
      capture_ffmpeg "${w}" "${h}" "${sec}" && CAPTURED=1 && break
      ;;
  esac
  # 失败后给驱动一点时间
  sleep 0.5
done

if [ "${CAPTURED}" -ne 1 ]; then
  echo "[FAIL] 所有采集方式均失败。"
  echo "  1) pkill -9 ffmpeg; fuser -k ${DEVICE} 2>/dev/null; 拔插 USB 等 5 秒"
  echo "  2) 诊断: v4l2-ctl -d ${DEVICE} --all | head -40"
  echo "  3) 仍失败可重置驱动: sudo modprobe -r uvcvideo; sleep 1; sudo modprobe uvcvideo"
  exit 1
fi

echo "[OK] 已保存: ${OUT} ($(du -h "${OUT}" | cut -f1))"

export PYTHONPATH="${CODE_DIR}:${PYTHONPATH:-}"
python3 - <<PY
import cv2, sys
sys.path.insert(0, "${CODE_DIR}")
from uncertainty_core import compute_uncertainty
img = cv2.imread("${OUT}")
if img is None:
    print("[FAIL] OpenCV 无法读取图片")
    sys.exit(1)
r = compute_uncertainty(img, det_confidence=0.8)
print(f"分辨率: {img.shape[1]}x{img.shape[0]}")
print(f"S_blur = {r['blur_score']:.1f}   U = {r['uncertainty']:.3f}")
print("（障碍物推近时 S_blur 应变低、U 应变高）")
PY
