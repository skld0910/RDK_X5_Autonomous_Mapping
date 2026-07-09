#!/usr/bin/env bash
# 官方存图 — wheeltec_nav2 save_map.launch.py 等价
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common_env.sh"

NAME="${1:-my_room}"

if ros2 pkg prefix wheeltec_nav2 >/dev/null 2>&1; then
  echo "[官方] wheeltec_nav2 save_map.launch.py"
  exec ros2 launch wheeltec_nav2 save_map.launch.py
fi

OUT="${MAP_DIR:-$HOME/maps}"
mkdir -p "${OUT}"
echo "[官方等价] map_saver_cli -> ${OUT}/${NAME}"
ros2 run nav2_map_server map_saver_cli -f "${OUT}/${NAME}"
ls -lh "${OUT}/${NAME}.pgm" "${OUT}/${NAME}.yaml"
