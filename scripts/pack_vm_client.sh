#!/usr/bin/env bash
# 整合工程 — 打包 VM RViz + 遥控客户端
set -eo pipefail

# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"

OUT="${1:-/tmp/vm_teleop_client.tgz}"
STAGE="$(mktemp -d)"
cleanup() { rm -rf "${STAGE}"; }
trap cleanup EXIT

mkdir -p "${STAGE}/scripts" "${STAGE}/config"

FILES=(
  run_teleop_vm_keyboard.sh
  run_teleop_mapping_vm.sh
  mapping_teleop_latch.py
  vm_mapping_env.sh
  load_mapping_motion_profile.sh
  verify_vm_teleop_ready.sh
  verify_vm_rviz_map.sh
)

for f in "${FILES[@]}"; do
  cp "${MOTOR_SCRIPTS}/${f}" "${STAGE}/scripts/"
done
cp "${RDK_AM_CHASSIS}/config/mapping_motion_profile.yaml" "${STAGE}/config/"
cp "${RDK_AM_LIDAR}/config/rdk_x5_slam_vm.rviz" "${STAGE}/config/"
chmod +x "${STAGE}/scripts/"*.sh

cat > "${STAGE}/README.txt" <<EOF
VM RViz 客户端 — 解压到 VM (例如 ~/vm_mapping)

  tar xzf vm_teleop_client.tgz -C ~/vm_mapping

  export ROS_DOMAIN_ID=0
  source /opt/ros/humble/setup.bash
  bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
  ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz

整合工程: ${RDK_AM_ROOT}
EOF

tar czf "${OUT}" -C "${STAGE}" .
echo "[OK] VM 客户端包: ${OUT}"
ls -lh "${OUT}"
