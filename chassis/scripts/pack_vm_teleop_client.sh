#!/usr/bin/env bash
# Pack minimal VM teleop + RViz client files for copy to VM (run on RDK).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_YDLIDAR="/root/workspace/ydlidar_ws"
OUT="${1:-/tmp/vm_teleop_client.tgz}"
STAGE="$(mktemp -d)"

cleanup() {
  rm -rf "${STAGE}"
}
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
  cp "${SCRIPT_DIR}/${f}" "${STAGE}/scripts/"
done
cp "${PROJECT_DIR}/config/mapping_motion_profile.yaml" "${STAGE}/config/"
if [ -f "${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz" ]; then
  cp "${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz" "${STAGE}/config/"
fi
chmod +x "${STAGE}/scripts/"*.sh

cat > "${STAGE}/README.txt" <<'EOF'
VM teleop + RViz client — unpack on VM (e.g. ~/vm_mapping)

  tar xzf vm_teleop_client.tgz -C ~/vm_mapping

RViz (after RDK T1~T3 up, robot moved slightly):
  export ROS_DOMAIN_ID=0
  source /opt/ros/humble/setup.bash
  bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh
  ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz

If Map shows Resolution=0, use MapMarkers display (gray/black grid).

Keyboard teleop:
  bash ~/vm_mapping/scripts/run_teleop_vm_keyboard.sh

Preflight:
  bash ~/vm_mapping/scripts/verify_vm_teleop_ready.sh

RDK must run full mapped stack T1~T3 before VM RViz.
VM uses /opt/ros/humble (not tros).
EOF

tar czf "${OUT}" -C "${STAGE}" .
echo "Created: ${OUT}"
echo ""
echo "Copy to VM:"
echo "  scp ${OUT} skld@VM_IP:~/Desktop/"
echo "  scp ${WS_YDLIDAR}/config/rdk_x5_slam_vm.rviz skld@VM_IP:~/Desktop/"
echo ""
echo "On VM:"
echo "  mkdir -p ~/vm_mapping && tar xzf ~/Desktop/vm_teleop_client.tgz -C ~/vm_mapping"
echo "  bash ~/vm_mapping/scripts/verify_vm_rviz_map.sh"
echo "  ros2 run rviz2 rviz2 -d ~/vm_mapping/config/rdk_x5_slam_vm.rviz"
