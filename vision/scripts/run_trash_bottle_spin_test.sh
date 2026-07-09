#!/usr/bin/env bash
# 物品② bottle 捡垃圾 — 独立测试（检测 → 转360° → 复检 → 前进）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAMERA_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MOTOR_SCRIPTS="/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts"
CFG="${CAMERA_ROOT}/config/yolo_trash_bottle.yaml"

usage() {
  cat <<EOF
用法: $0 <子命令> [选项]

子命令:
  detect [图片]     常驻 daemon 快速检测（默认 /tmp/bottle_glass_close_calib.jpg）
  detect-slow [图片] 冷启动检测（~20s/次，调试用）
  detect-live       摄像头拍一帧再检测
  run               实车：巡航检测 → 转圈 → 复检（需底盘）
  dry               实车逻辑但不发 cmd_vel
  mock              mock YOLO 分数，测状态机（需底盘，或 dry 一起看）
  monitor           查看 /trash_pickup/* 话题说明

前置（run / dry / mock）:
  终端1: ${MOTOR_SCRIPTS}/run_chassis.sh
  终端2: $0 run

状态监控:
  ros2 topic echo /trash_pickup/state
  ros2 topic echo /trash_pickup/bottle_score

说明:
  - 常驻 daemon: 模型只加载一次，单次 YOLO ~0.02s（旧版冷启动 ~20s）
  - 巡航周期 ≈ 采帧0.6s + YOLO0.02s ≈ 0.7s（约 1.4 Hz 检测）
  - 推荐先用 detect 验证 bottle score
EOF
}

source_ros() {
  set +u
  if [ -f /opt/tros/humble/setup.bash ]; then source /opt/tros/humble/setup.bash
  elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
  if [ -f "${MOTOR_SCRIPTS%/scripts}/ros2_ws/install/setup.bash" ]; then
    source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
  fi
  set -e
}

check_chassis() {
  source_ros
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  local missing=()
  for t in /imu /odom; do
    if ! timeout 3 ros2 topic info "$t" >/dev/null 2>&1; then
      missing+=("$t")
    fi
  done
  if [ ${#missing[@]} -gt 0 ]; then
    echo "ERROR: 以下话题未发布: ${missing[*]}"
    echo "  请先: ${MOTOR_SCRIPTS}/run_chassis.sh"
    exit 1
  fi
  echo "[OK] 底盘话题 /imu /odom 可用"
}

run_detect() {
  local img="${1:-/tmp/bottle_glass_close_calib.jpg}"
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${PYTHONPATH:-}"
  python3 - <<PY
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from yolo_bpu_daemon import YoloBpuDaemon
from trash_bottle_yolo import (
    load_trash_bottle_config,
    bottle_passes_threshold,
    set_daemon,
)

img = Path("${img}")
cfg = load_trash_bottle_config(Path("${CFG}"))

rclpy.init()
node = Node("bottle_detect_fast")
print(">>> 启动 YOLO 常驻 daemon ...")
daemon = YoloBpuDaemon()
set_daemon(daemon)

t0 = time.time()
for i in range(3):
    det = daemon.detect_file(img)
    print(
        f"  [{i+1}] score={det.bottle_score:.4f}  "
        f"latency={det.latency_ms:.0f}ms  bbox={det.bbox}"
    )

print(f"\n=== 结果（第1次含预热）===")
print(f"bottle score = {det.bottle_score:.4f}")
print(f"触发阈值     = {cfg['confidence']['min_score']}")
print(f"首次触发     = {bottle_passes_threshold(det.bottle_score, cfg, recheck=False)}")
print(f"总耗时(3次)  = {time.time()-t0:.2f}s")

daemon.stop()
set_daemon(None)
try:
    if rclpy.ok():
        node.destroy_node()
        rclpy.shutdown()
except Exception:
    pass
PY
}

run_detect_live() {
  local out="/tmp/bottle_live_test.jpg"
  bash "${SCRIPT_DIR}/camera_check.sh" "${out}"
  echo ""
  echo ">>> 【说明】detect-live 仅做拍照+YOLO 测试，不会控制小车转圈"
  echo ">>> 实车自动识别转圈请用: $0 run"
  echo ""
  run_detect "${out}"
}

run_node() {
  local extra=("$@")
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${PYTHONPATH:-}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  check_chassis
  echo ">>> 【重要】终端1 run_chassis.sh 必须保持运行，不要用 Ctrl+C 关闭"
  echo ">>> 启动 trash_bottle_spin_node（Ctrl+C 停）"
  echo ">>> 有色饮料瓶放正前方，score≥$(python3 -c "import yaml;print(yaml.safe_load(open('${CFG}'))['confidence']['min_score'])") 且框够大才触发"
  sleep 2
  exec python3 "${SCRIPT_DIR}/trash_bottle_spin_node.py" --config "${CFG}" "${extra[@]}"
}

case "${1:-help}" in
  detect)
    shift
    run_detect "${1:-/tmp/bottle_glass_close_calib.jpg}"
    ;;
  detect-slow)
    shift
    source_ros
    export PYTHONPATH="${CAMERA_ROOT}:${PYTHONPATH:-}"
    python3 - <<PY
from pathlib import Path
from trash_bottle_yolo import load_trash_bottle_config, run_tros_yolo_on_image, bottle_passes_threshold
cfg = load_trash_bottle_config(Path("${CFG}"))
img = Path("${1:-/tmp/bottle_glass_close_calib.jpg}")
print(f">>> 冷启动检测: {img}")
det = run_tros_yolo_on_image(img, verbose=True)
print(f"bottle score={det.bottle_score:.4f}  latency={det.latency_ms:.0f}ms")
PY
    ;;
  detect-live)
    run_detect_live
    ;;
  run)
    shift
    run_node "$@"
    ;;
  dry)
    shift
    run_node --dry-run "$@"
    ;;
  mock)
    shift
    run_node --mock-yolo --mock-score 0.68 "$@"
    ;;
  monitor)
    cat <<EOF
监控命令:
  ros2 topic echo /trash_pickup/state
  ros2 topic echo /trash_pickup/bottle_score
  ros2 topic echo /trash_pickup/bottle_detected
  ros2 topic echo /trash_pickup/spin_done
  ros2 topic echo /trash_pickup/recheck_result
  ros2 topic echo /trash_pickup/bottle_cleared
EOF
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    echo "未知子命令: $1"
    usage
    exit 1
    ;;
esac
