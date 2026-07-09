#!/usr/bin/env bash
# 整合工程 — 停止底盘/雷达/SLAM/视觉全部节点
set -eo pipefail

# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"

exec "${MOTOR_SCRIPTS}/stop_car.sh" "$@"
