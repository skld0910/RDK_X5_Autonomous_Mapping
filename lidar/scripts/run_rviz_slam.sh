#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/tros/humble/setup.bash
set -u

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/var/run/lightdm/root/:0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"

echo "RViz 阶段 4 SLAM: Fixed Frame=map"
echo "  灰白 Marker=/map_markers (建图)  红色 LaserScan=/scan (实时)"
echo "  沿墙缓慢平移，每走 0.3–0.5 m 停 2–3 秒，不要只举高或原地转圈"

exec rviz2 -d /root/workspace/ydlidar_ws/config/slam_static.rviz
