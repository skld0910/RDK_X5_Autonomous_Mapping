#!/usr/bin/env bash
# =============================================================================
# run_vision_behavior_test.sh — 视觉避障统一入口
#
# 常用子命令：
#   run-dual        最终验收 T5：bottle + 纸盒双目标巡航（dual_vision/）
#   detect-boxed    原厂 TROS YOLO 框图 + 终端置信度（写报告用，~10s/帧）
#   detect-tros     同上，标定推荐
#   run / run-bottle / run-obstacle  单模式实车
#
# 路径：自动识别整合工程（../chassis、../lidar）或回退旧 workspace
# 前置（run/run-dual）：T1 底盘 + T2 雷达；与 teleop 不可同时发 /cmd_vel
# =============================================================================
set -eu

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAMERA_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
# 整合工程检测：vision 的上级的上级含 chassis + lidar
_integrated_root="$(cd "${SCRIPT_DIR}/../.." && pwd)"
if [ -d "${_integrated_root}/chassis/scripts" ] && [ -d "${_integrated_root}/lidar/scripts" ]; then
  MOTOR_SCRIPTS="${MOTOR_SCRIPTS:-${_integrated_root}/chassis/scripts}"
  LIDAR_SCRIPTS="${LIDAR_SCRIPTS:-${_integrated_root}/lidar/scripts}"
else
  MOTOR_SCRIPTS="${MOTOR_SCRIPTS:-/root/workspace/RDK_X5_WHEELTEC_Motor_Test/scripts}"
  LIDAR_SCRIPTS="${LIDAR_SCRIPTS:-/root/workspace/ydlidar_ws/scripts}"
fi
MASTER_CFG="${CAMERA_ROOT}/dual_vision/dual_behaviors.yaml"

clear_yolo_test_frames() {
  python3 - <<PY
from pathlib import Path
import sys
sys.path.insert(0, "${CAMERA_ROOT}")
from yolo_test_frame_sink import clear_yolo_test_frames
d = clear_yolo_test_frames()
print(f"[OK] 已清空 YOLO 测试框图: {d}")
PY
}

YOLO_FRAME_DIR="${CAMERA_ROOT}/output/yolo_test_frames"

usage() {
  cat <<EOF
用法: $0 <子命令>

子命令:
  detect-live       拍一帧，显示 bottle + 纸盒 + YOLO 全部 top 类
  detect-boxed      原厂 TROS 框图 + 终端数据（与 detect-tros 同源，~10s）
  detect-tros       原厂 TROS 框图 render_feedback_0_0.jpeg（慢 ~10s，标定推荐）
  calibrate-obstacle  等同 detect-tros
  calibrate-obstacle-live  多帧 live 采样 + 不确定度写回 yolo_obstacle.yaml（推荐）
  capture-ref-init      新建参考图库并从旧标定目录导入（可选）
  capture-ref           交互式多角度拍照 → output/obstacle_ref_library/
  capture-ref-once      拍一张参考图（自动编号 ref_XXX.jpg）
  capture-ref-bottle      交互式采集 bottle 参考图 → output/bottle_ref_library/
  capture-ref-bottle-once 拍一张 bottle 参考图
  verify-ref-library    检查参考图库张数与互比相似度
  verify-ref            库内回放验证（每张 vs 全库，sim≥阈值）
  verify-ref-live       库内回放 + live 采帧验证（触发位实车）
  run               实车统一行为（默认不存框图，识别最快）
  run-dual          双目标同等优先级（dual_vision/，bottle 用独立副本配置）
  run-bottle        仅 bottle 行为
  run-obstacle      纸盒绕障测试
  dry               不发 cmd_vel
  monitor           话题说明

实车可选：加 --save-yolo-frames 才写入 yolo_test_frames（TROS 慢，会拖慢识别）

标定仍用 detect-tros / detect-boxed（单帧，不影响实车巡航）

YOLO 测试框图目录:
  ${YOLO_FRAME_DIR}
  （仅 detect-tros / detect-boxed / run --save-yolo-frames 时写入）

前置（run / dry）:
  终端1: ${MOTOR_SCRIPTS}/run_chassis.sh
  终端2: ${LIDAR_SCRIPTS}/run_ydlidar_sdk.sh
  终端3: $0 run
EOF
}

source_ros() {
  set +u
  if [ -f /opt/tros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/tros/humble/setup.bash
  elif [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  fi
  if [ -f "${MOTOR_SCRIPTS%/scripts}/ros2_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source /root/workspace/RDK_X5_WHEELTEC_Motor_Test/ros2_ws/install/setup.bash
  fi
  set -e
}

check_chassis() {
  source_ros
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  for t in /imu /odom; do
    if ! timeout 3 ros2 topic info "$t" >/dev/null 2>&1; then
      echo "ERROR: $t 不可用，请先 run_chassis.sh"
      exit 1
    fi
  done
  if ! timeout 6 ros2 topic echo /imu --once >/dev/null 2>&1; then
    echo "ERROR: /imu topic 存在但无数据 — T1 底盘可能已退出或未校准完成"
    echo "  请确认 run_chassis.sh 终端仍运行，且已出现 Gyro bias calibrated"
    exit 1
  fi
  echo "[OK] /imu /odom"
}

release_camera_if_busy() {
  if fuser /dev/video0 >/dev/null 2>&1; then
    holders="$(fuser /dev/video0 2>/dev/null || true)"
    echo "WARN: /dev/video0 被占用 (${holders})，释放后重试..."
    fuser -k /dev/video0 >/dev/null 2>&1 || true
    sleep 1
  fi
}

kill_stale_yolo_daemons() {
  if pgrep -f 'dnn_node_example.*trash_bottle' >/dev/null 2>&1; then
    echo "WARN: 清理残留 YOLO BPU 进程（上次未正常退出）..."
    pkill -f 'dnn_node_example.*trash_bottle' 2>/dev/null || true
    sleep 0.8
  fi
}

check_camera_probe() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  python3 - <<PY
import sys
sys.path.insert(0, "${CAMERA_ROOT}")
from capture_util import open_fast_capture
try:
    cap = open_fast_capture(backend="opencv", pipeline=True)
    frame = cap.read(timeout_sec=12)
    hz = cap.estimated_hz
    backend = cap.backend
    cap.close()
except Exception as exc:
    print(f"ERROR: 摄像头探针失败: {exc}")
    print("  请先 Ctrl+C 停掉: run_static_test.sh live / run_collect.sh / 其它 run 节点")
    print("  或执行: fuser -k /dev/video0")
    raise SystemExit(1)
if frame is None:
    print("ERROR: 摄像头 12s 内无有效帧 — 检查 USB 连接或释放 /dev/video0")
    raise SystemExit(1)
print(f"[OK] 摄像头 probe backend={backend} ~{hz:.0f}ms/帧")
PY
}

check_lidar() {
  source_ros
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  if ! timeout 3 ros2 topic info /scan >/dev/null 2>&1; then
    echo "ERROR: /scan 不可用 — 纸盒/bottle 绕障需要雷达"
    echo "  请先开终端2: ${LIDAR_SCRIPTS}/run_ydlidar_sdk.sh"
    exit 1
  fi
  echo "[OK] /scan"
}

detect_live() {
  clear_yolo_test_frames
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  python3 - <<PY
import rclpy
from pathlib import Path
import cv2
from capture_util import V4L2MjpegCapture
from yolo_bpu_daemon import YoloBpuDaemon
from trash_bottle_yolo import load_trash_bottle_config, bottle_triggers, set_daemon
from obstacle_yolo import load_obstacle_config
from vision_detect import (
    detect_frame,
    effective_obstacle_thresh,
    format_top_detections,
    obstacle_trigger_reason,
    load_vision_behaviors_config,
)

master = load_vision_behaviors_config(Path("${MASTER_CFG}"))
root = Path("${CAMERA_ROOT}")
bottle_cfg = load_trash_bottle_config(root / master["behaviors"]["bottle"]["config"])
obstacle_cfg = load_obstacle_config(root / master["behaviors"]["obstacle"]["config"])
margin = float(master.get("behaviors", {}).get("obstacle", {}).get("detection_score_margin", 0.0))
out = Path("/tmp/obstacle_live_test.jpg")

rclpy.init()
daemon = YoloBpuDaemon()
set_daemon(daemon)
cap = V4L2MjpegCapture()
print(">>> 采帧中（纸盒放正前方、尽量居中）...")
frame = cap.read(timeout_sec=8)
if frame is None:
    raise SystemExit("[FAIL] 采帧失败：请先 Ctrl+C 停掉 run 节点，或检查 USB 摄像头")
cv2.imwrite(str(out), frame)
print(f"[OK] 已保存: {out}  cap={cap.last_capture_ms:.0f}ms")

fr = detect_frame(frame, obstacle_cfg=obstacle_cfg, score_margin=margin)
b = fr.bottle
print(f"\n--- bottle ---")
print(f"score={b.bottle_score:.3f}  触发={bottle_triggers(b, bottle_cfg)}  阈值>={bottle_cfg['confidence']['min_score']}")
print(f"\n--- 纸盒（映射类: refrigerator / suitcase / book）---")
if fr.obstacle:
    h = fr.obstacle
    print(f"命中: {h.coco_class} score={h.score:.3f}  {obstacle_trigger_reason(h, obstacle_cfg, margin)}")
else:
    print("映射类: 无命中")
print(f"YOLO top: {format_top_detections(b.all_detections)}  ({fr.latency_ms:.0f}ms)")
print("\n--- 各类有效阈值（含 margin）---")
for cls in obstacle_cfg.get("obstacle_classes", {}):
    print(f"  {cls}: ≥{effective_obstacle_thresh(cls, obstacle_cfg, margin):.2f}")
mapped = {"refrigerator", "suitcase", "book"}
raw = [(c, s) for c, s, _ in (b.all_detections or []) if c in mapped]
if raw:
    print("映射类原始输出:", ", ".join(f"{c}:{s:.3f}" for c, s in sorted(raw, key=lambda x: -x[1])))
else:
    print("映射类原始输出: （YOLO 未输出 refrigerator/suitcase/book）")
    print("  → 请把纸箱拉近、居中，占画面高度 50%+，棕色矩形效果最好")
daemon.stop()
set_daemon(None)
rclpy.shutdown()
PY
}

calibrate_obstacle() {
  detect_tros "$@"
}

capture_ref_init() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/capture_obstacle_ref_photo.py" --init-from-old "$@"
}

capture_ref() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/capture_obstacle_ref_photo.py" "$@"
}

capture_ref_once() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/capture_obstacle_ref_photo.py" --once "$@"
}

capture_bottle_ref() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/capture_bottle_ref_photo.py" "$@"
}

capture_bottle_ref_once() {
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/capture_bottle_ref_photo.py" --once "$@"
}

verify_ref_library() {
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/verify_obstacle_ref_library.py" "$@"
}

verify_ref() {
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/verify_obstacle_ref_live.py" "$@"
}

verify_ref_live() {
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/verify_obstacle_ref_live.py" --live "$@"
}

detect_tros() {
  clear_yolo_test_frames
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/detect_tros_render.py" "$@"
}

detect_boxed() {
  clear_yolo_test_frames
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  exec python3 "${SCRIPT_DIR}/detect_live_render.py" "$@"
}

run_dual_node() {
  check_chassis
  check_lidar
  kill_stale_yolo_daemons
  release_camera_if_busy
  check_camera_probe
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  exec python3 "${SCRIPT_DIR}/dual_vision_node.py" "$@"
}

run_node() {
  check_chassis
  check_lidar
  kill_stale_yolo_daemons
  release_camera_if_busy
  check_camera_probe
  source_ros
  export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  exec python3 "${SCRIPT_DIR}/vision_behavior_node.py" \
    --master-config "${MASTER_CFG}" "$@"
}

main() {
  local cmd="${1:-}"
  shift || true
  case "${cmd}" in
    detect-live) detect_live ;;
    detect-boxed) detect_boxed "$@" ;;
    detect-tros) detect_tros "$@" ;;
    calibrate-obstacle) calibrate_obstacle "$@" ;;
    run) run_node "$@" ;;
    run-dual) run_dual_node "$@" ;;
    run-bottle) run_node --bottle-only "$@" ;;
    run-obstacle) run_node --obstacle-only "$@" ;;
    calibrate-obstacle-live)
      source_ros
      export PYTHONPATH="${CAMERA_ROOT}:${SCRIPT_DIR}:${PYTHONPATH:-}"
      exec python3 "${SCRIPT_DIR}/calibrate_obstacle_live.py" \
        --master-config "${MASTER_CFG}" --write "$@"
      ;;
    capture-ref-init) capture_ref_init "$@" ;;
    capture-ref) capture_ref "$@" ;;
    capture-ref-once) capture_ref_once "$@" ;;
    capture-ref-bottle) capture_bottle_ref "$@" ;;
    capture-ref-bottle-once) capture_bottle_ref_once "$@" ;;
    verify-ref-library) verify_ref_library "$@" ;;
    verify-ref) verify_ref "$@" ;;
    verify-ref-live) verify_ref_live "$@" ;;
    dry) run_node --dry-run "$@" ;;
    monitor)
      cat <<EOF
/vision_behavior/state      阶段:行为
/vision_behavior/active     bottle | obstacle | idle
/trash_pickup/bottle_score
/vision_behavior/obstacle_score
/rect_detour/state
EOF
      ;;
    -h|--help|"") usage ;;
    *)
      echo "未知子命令: ${cmd}"
      usage
      exit 1
      ;;
  esac
}

main "$@"
