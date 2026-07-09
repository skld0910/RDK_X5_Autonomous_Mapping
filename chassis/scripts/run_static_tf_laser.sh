#!/usr/bin/env bash
# Deprecated: laser static TF is defined in mini_4wd_robot.urdf (robot_state_publisher).
# Do not run a separate static_transform_publisher for laser — it conflicts with URDF.
set -euo pipefail

echo "[DEPRECATED] run_static_tf_laser.sh — laser TF comes from URDF (mini_4wd_robot.urdf laser_joint)."
echo "  Tune mount angles in: RDK_X5_WHEELTEC_Motor_Test/ros2_ws/src/wheeltec_c30d_driver/urdf/mini_4wd_robot.urdf"
echo "  Then: colcon build --packages-select wheeltec_c30d_driver && restart T1 (--no-tf)."
exit 0
