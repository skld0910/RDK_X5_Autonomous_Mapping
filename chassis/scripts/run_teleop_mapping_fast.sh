#!/usr/bin/env bash
# Mapping teleop with fast-turn profile (0.35 rad/s) for C30D cornering.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MAPPING_MOTION_PROFILE="${SCRIPT_DIR}/../config/mapping_motion_profile_fast.yaml"
export TELEOP_TURN="${TELEOP_TURN:-0.35}"
export TELEOP_SPEED="${TELEOP_SPEED:-0.08}"

exec "${SCRIPT_DIR}/run_teleop_mapping.sh"
