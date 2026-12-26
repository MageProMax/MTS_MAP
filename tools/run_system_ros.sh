#!/bin/bash
set -euo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ${RM_SYSTEM_ROS_RUN:-0} != 1 ]]; then
  # Keep desktop connectivity for Gazebo/RViz without importing Conda's Qt paths.
  desktop_env=()
  for desktop_var in DISPLAY XAUTHORITY WAYLAND_DISPLAY XDG_RUNTIME_DIR ROS_LOCALHOST_ONLY; do
    if [[ -v $desktop_var ]]; then
      desktop_env+=("$desktop_var=${!desktop_var}")
    fi
  done
  exec env -i HOME="$HOME" USER="${USER:-user}" LANG=C.UTF-8 PATH=/usr/bin:/bin:/usr/sbin:/sbin \
    "${desktop_env[@]}" \
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}" ROS_LOG_DIR="$workspace/artifacts/p0_p1/ros_logs" \
    RM_SYSTEM_ROS_RUN=1 /bin/bash "$0" "$@"
fi
cd "$workspace"
set +u
source /opt/ros/humble/setup.bash
source install/local_setup.bash
set -u
export LD_LIBRARY_PATH="$workspace/build/vendor/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/usr/lib/python3/dist-packages:$workspace/src/rm_mts_map:$workspace/src/rm_visual_perception:$workspace/src/rm_semantic_memory:$workspace/src/rm_semantic_navigation:$workspace/src/rm_task_agent:${PYTHONPATH:-}"
exec "$@"
