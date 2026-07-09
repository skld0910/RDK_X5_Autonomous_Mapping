#!/usr/bin/env bash
# Verify teleop / smoother / SLAM / driver motion params stay in sync.
# Reads mapping_motion_profile.yaml as source of truth.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PROFILE="${MAPPING_MOTION_PROFILE:-${PROJECT_DIR}/config/mapping_motion_profile.yaml}"
SMOOTHER_CFG="${PROJECT_DIR}/config/cmd_vel_smoother_mapping.yaml"
SLAM_CFG="/root/workspace/ydlidar_ws/config/mapper_params_wheeltec_official.yaml"
SLAM_CFG_ALT="/root/workspace/ydlidar_ws/config/mapper_params_rdk.yaml"
DRIVER_PY="${PROJECT_DIR}/ros2_ws/src/wheeltec_c30d_driver/wheeltec_c30d_driver/c30d_driver_node.py"

PASS=0
FAIL=0

profile_val() {
  grep -E "^${1}:" "${PROFILE}" | head -1 | awk '{print $2}'
}

yaml_param() {
  local file="$1"
  local key="$2"
  grep -E "${key}:" "${file}" | head -1 | awk '{print $2}'
}

slam_param() {
  grep -E "^\s+${1}:" "${SLAM_CFG}" | head -1 | awk '{print $2}'
}

slam_param_bool() {
  grep -E "^\s+${1}:" "${SLAM_CFG}" | head -1 | awk '{print $2}'
}

driver_min_wz_default() {
  grep -E '^DEFAULT_MIN_WZ_DEADBAND\s*=' "${DRIVER_PY}" | head -1 | sed 's/.*= //' | tr -d '\r' | xargs
}

driver_param_default() {
  if grep -qE "declare_parameter\('min_wz_deband', DEFAULT_MIN_WZ_DEADBAND\)" "${DRIVER_PY}"; then
    driver_min_wz_default
  else
    grep -E "declare_parameter\('min_wz_deband'" "${DRIVER_PY}" | head -1 | sed "s/.*, //" | tr -d ' )\r' | xargs
  fi
}

check_eq() {
  local label="$1"
  local expected="$2"
  local actual="$3"
  local hint="$4"
  expected="$(echo "${expected}" | tr -d '\r' | xargs)"
  actual="$(echo "${actual}" | tr -d '\r' | xargs)"
  if python3 - "${expected}" "${actual}" <<'PY'
import sys
a, b = sys.argv[1], sys.argv[2]
try:
    sys.exit(0 if abs(float(a) - float(b)) < 1e-9 else 1)
except ValueError:
    sys.exit(0 if a == b else 1)
PY
  then
    echo "PASS: ${label} = ${expected}"
    PASS=$((PASS + 1))
  else
    echo "FAIL: ${label} — profile=${expected}, found=${actual}"
    echo "       Fix: ${hint}"
    FAIL=$((FAIL + 1))
  fi
}

echo "=== Mapping motion alignment check ==="
echo "  Source: ${PROFILE}"
echo "  SLAM:   ${SLAM_CFG} (T3 default)"
echo ""

if [ ! -f "${PROFILE}" ]; then
  echo "FAIL: motion profile missing: ${PROFILE}"
  exit 1
fi
if [ ! -f "${SLAM_CFG}" ]; then
  echo "FAIL: SLAM config missing: ${SLAM_CFG}"
  exit 1
fi

P_LINEAR="$(profile_val linear_speed)"
P_ANGULAR="$(profile_val angular_speed)"
P_MIN_WZ="$(profile_val min_wz_out)"
P_SLAM_DIST="$(profile_val slam_minimum_travel_distance)"
P_SLAM_HEAD="$(profile_val slam_minimum_travel_heading)"

S_MIN_WZ="$(yaml_param "${SMOOTHER_CFG}" min_wz_out)"
SLAM_DIST="$(slam_param minimum_travel_distance)"
SLAM_HEAD="$(slam_param minimum_travel_heading)"
SLAM_TIME="$(slam_param minimum_time_interval)"
SLAM_TF_TO="$(slam_param transform_timeout)"
SLAM_PRECISE="$(slam_param_bool check_min_dist_and_heading_precisely)"
D_MIN_WZ="$(driver_min_wz_default)"
D_PARAM="$(driver_param_default 2>/dev/null || true)"

check_eq "smoother min_wz_out" "${P_MIN_WZ}" "${S_MIN_WZ}" \
  "sync ${SMOOTHER_CFG} min_wz_out with profile"
check_eq "SLAM minimum_travel_distance" "${P_SLAM_DIST}" "${SLAM_DIST}" \
  "sync ${SLAM_CFG} with profile"
check_eq "SLAM minimum_travel_heading" "${P_SLAM_HEAD}" "${SLAM_HEAD}" \
  "sync ${SLAM_CFG} with profile"
check_eq "SLAM minimum_time_interval" "0.25" "${SLAM_TIME}" \
  "sync ${SLAM_CFG} minimum_time_interval with profile"
check_eq "SLAM transform_timeout" "2.0" "${SLAM_TF_TO}" \
  "sync ${SLAM_CFG} transform_timeout with profile"
check_eq "SLAM check_min_dist_and_heading_precisely" "true" "${SLAM_PRECISE}" \
  "set check_min_dist_and_heading_precisely: true in ${SLAM_CFG}"
check_eq "driver DEFAULT_MIN_WZ_DEADBAND" "${P_MIN_WZ}" "${D_MIN_WZ}" \
  "sync ${DRIVER_PY} DEFAULT_MIN_WZ_DEADBAND with profile"

if [ -n "${D_PARAM}" ]; then
  check_eq "driver min_wz_deband ROS param default" "${P_MIN_WZ}" "${D_PARAM}" \
    "sync declare_parameter default in ${DRIVER_PY}"
fi

if [ -f "${SLAM_CFG_ALT}" ]; then
  ALT_HEAD="$(grep -E '^\s+minimum_travel_heading:' "${SLAM_CFG_ALT}" | head -1 | awk '{print $2}')"
  if [ "${ALT_HEAD}" = "${P_SLAM_HEAD}" ]; then
    echo "INFO: mapper_params_rdk.yaml heading also matches profile (${ALT_HEAD})"
  else
    echo "WARN: mapper_params_rdk.yaml heading=${ALT_HEAD} (secondary; T3 uses wheeltec_official)"
  fi
fi

python3 - <<PY
linear = float("${P_LINEAR}")
angular = float("${P_ANGULAR}")
dist = float("${P_SLAM_DIST}")
head = float("${P_SLAM_HEAD}")
sec_lin = dist / linear if linear > 0 else 999
sec_turn = head / angular if angular > 0 else 999
print(f"INFO: profile linear={linear} angular={angular} min_wz=${P_MIN_WZ}")
print(f"INFO: straight scan insert ~{sec_lin:.2f}s  turn insert ~{sec_turn:.2f}s")
ok = 0.5 <= sec_lin <= 3.0 and 0.4 <= sec_turn <= 2.5
print("PASS: speed/SLAM timing ratio OK" if ok else "WARN: review speed vs SLAM thresholds in profile")
PY

echo ""
echo "Summary: ${PASS} passed alignment checks, ${FAIL} failed"
if [ "${FAIL}" -gt 0 ]; then
  echo "Edit all files listed above to match ${PROFILE}, then re-run."
  exit 1
fi
echo "All motion params aligned. Safe to map with current profile."
exit 0
