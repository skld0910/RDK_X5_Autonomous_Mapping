#!/usr/bin/env bash
# Post-flash acceptance: run after OLED shows 4WD (all four wheels should spin).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "=== C30D 4WD post-flash acceptance ==="
echo "Before running: confirm OLED shows 4WD, wheels off ground, Motor enable ON."
echo ""

bash "${SCRIPT_DIR}/preflight_check.sh"

echo ""
echo "Starting driver in background..."
pkill -f c30d_driver_node 2>/dev/null || true
pkill -f wheeltec_robot.launch 2>/dev/null || true
sleep 1
bash "${SCRIPT_DIR}/run_chassis.sh" &
DRV_PID=$!
for _ in 1 2 3 4 5 6 7 8 9 10; do
  sleep 1
  pgrep -f c30d_driver_node >/dev/null && break
done

if ! pgrep -f c30d_driver_node >/dev/null; then
  echo "[FAIL] Driver did not start."
  exit 1
fi
echo "[OK] Driver running."

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/source_env.sh"

echo ""
echo "--- Odom before forward test ---"
BEFORE=$(ros2 topic echo /odom --once 2>/dev/null | grep -A1 "position:" | grep "x:" | head -1 | awk '{print $2}' || echo "0")
echo "position.x before: ${BEFORE}"

echo ""
echo "--- Forward test 0.1 m/s x 3s ---"
bash "${SCRIPT_DIR}/motor_test_forward.sh"

echo ""
echo "--- Odom after forward test ---"
AFTER=$(ros2 topic echo /odom --once 2>/dev/null | grep -A1 "position:" | grep "x:" | head -1 | awk '{print $2}' || echo "0")
echo "position.x after:  ${AFTER}"

echo ""
echo "--- PowerVoltage ---"
ros2 topic echo /PowerVoltage --once

echo ""
echo "--- Rotate + stop ---"
bash "${SCRIPT_DIR}/motor_test_rotate.sh"
bash "${SCRIPT_DIR}/motor_test_stop.sh"

kill "${DRV_PID}" 2>/dev/null || pkill -f wheeltec_robot.launch 2>/dev/null || true

echo ""
echo "=== Manual check ==="
echo "  [ ] OLED first line: 4WD (not Diff)"
echo "  [ ] All FOUR wheels spun forward ~3s"
echo "  [ ] Rotate: left/right wheels opposite"
echo "  [ ] position.x increased (odom feedback OK)"
echo ""
echo "If only left wheels spin, firmware is still Diff — see stm32_reference/C30D_2.0_车型与烧录.md"
