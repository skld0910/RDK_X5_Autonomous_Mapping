#!/usr/bin/env bash
# Source motion defaults from config/mapping_motion_profile.yaml (bash-only parse).
# Usage: source load_mapping_motion_profile.sh && apply_mapping_motion_defaults

apply_mapping_motion_defaults() {
  local script_dir="${SCRIPT_DIR:-}"
  if [ -z "${script_dir}" ]; then
    script_dir="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
  fi
  local profile="${MAPPING_MOTION_PROFILE:-${script_dir}/../config/mapping_motion_profile.yaml}"
  if [ ! -f "${profile}" ]; then
    echo "WARN: motion profile not found: ${profile}" >&2
    TELEOP_SPEED="${TELEOP_SPEED:-0.08}"
    TELEOP_TURN="${TELEOP_TURN:-0.5}"
    return 0
  fi

  _motion_val() {
    grep -E "^${1}:" "${profile}" | head -1 | awk '{print $2}'
  }

  TELEOP_SPEED="${TELEOP_SPEED:-$(_motion_val linear_speed)}"
  TELEOP_TURN="${TELEOP_TURN:-$(_motion_val angular_speed)}"
  MIN_WZ_OUT="${MIN_WZ_OUT:-$(_motion_val min_wz_out)}"
  export MIN_WZ_OUT
}
