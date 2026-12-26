#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
[[ -f install/local_setup.bash ]] || { echo 'Run bash tools/build_system_ros.sh first.' >&2; exit 1; }
exec bash tools/run_system_ros.sh ros2 launch \
  "$PWD/src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py" "$@"
