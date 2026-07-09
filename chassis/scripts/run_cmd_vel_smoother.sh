#!/usr/bin/env bash
# cmd_vel smoother for mapping (T4a — between teleop and chassis).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CFG="${PROJECT_DIR}/config/cmd_vel_smoother_mapping.yaml"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/mapping_env.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/load_mapping_motion_profile.sh"
apply_mapping_motion_defaults

if pgrep -f 'cmd_vel_smoother.py' >/dev/null; then
  echo "ERROR: cmd_vel_smoother already running."
  exit 1
fi

MIN_WZ="${MIN_WZ_OUT:-0.20}"
echo "Starting cmd_vel smoother: /cmd_vel_teleop -> /cmd_vel @ 50 Hz (min_wz_out=${MIN_WZ})"
exec python3 "${SCRIPT_DIR}/cmd_vel_smoother.py" --ros-args \
  --params-file "${CFG}" \
  -p "min_wz_out:=${MIN_WZ}"
