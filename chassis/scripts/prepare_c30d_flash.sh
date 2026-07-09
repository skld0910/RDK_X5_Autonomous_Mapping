#!/usr/bin/env bash
# Locate WHEELTEC.hex and print C30D 4WD flash steps (ST-Link or UART ISP).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
GUIDE="${PROJECT_DIR}/stm32_reference/C30D_2.0_车型与烧录.md"

HEX_CANDIDATES=(
  "${PROJECT_DIR}/stm32_reference/WHEELTEC.hex"
  "${PROJECT_DIR}/../1.智能小车底盘开发参考程序/5. L150Pro_C30D(2.0)/OBJ/WHEELTEC.hex"
  "/root/workplace/1.智能小车底盘开发参考程序/5. L150Pro_C30D(2.0)/OBJ/WHEELTEC.hex"
  "$HOME/WHEELTEC.hex"
)

echo "=== C30D 4WD firmware flash preparation ==="
echo ""

FOUND=""
for p in "${HEX_CANDIDATES[@]}"; do
  if [ -f "$p" ]; then
    FOUND="$p"
    break
  fi
done

if [ -n "${FOUND}" ]; then
  echo "[OK] Found firmware: ${FOUND}"
  echo "     Copy to stm32_reference/ for convenience:"
  echo "       cp \"${FOUND}\" ${PROJECT_DIR}/stm32_reference/WHEELTEC.hex"
else
  echo "[!!] WHEELTEC.hex not found on this board."
  echo "     Download from Wheeltec netdisk:"
  echo "       1.智能小车底盘开发参考程序/5. L150Pro_C30D(2.0)/OBJ/WHEELTEC.hex"
  echo "     Or: https://www.wheeltec.net/down/class/index.php"
  echo ""
  echo "     After copy:"
  echo "       cp /path/to/WHEELTEC.hex ${PROJECT_DIR}/stm32_reference/WHEELTEC.hex"
fi

echo ""
echo "=== Flash methods (pick one) ==="
echo ""
echo "A) ST-Link (recommended)"
echo "   1. Connect ST-Link to C30D SWD (SWDIO, SWCLK, GND, 3.3V)"
echo "   2. STM32CubeProgrammer -> Connect -> Open WHEELTEC.hex -> Download"
echo "   3. Power cycle; OLED should show 4WD"
echo ""
echo "B) UART ISP via 串口1 (no ST-Link)"
echo "   1. USB-TTL to C30D 串口1 (TX<->RX cross, GND common)"
echo "   2. BOOT0=1, BOOT1=0, press RESET"
echo "   3. FlyMcu or STM32CubeProgrammer UART mode, load WHEELTEC.hex"
echo "   4. BOOT0=0, reset; OLED should show 4WD"
echo ""
echo "Full guide: ${GUIDE}"
echo ""
echo "After flash, run acceptance:"
echo "  bash ${SCRIPT_DIR}/verify_4wd_after_flash.sh"
