#!/bin/bash
# Ubuntu 22.04 + ROS 2 Humble. Does not install system packages or use the network.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
if [[ ${MTS_BUILD_ENV:-0} != 1 ]]; then
  exec env -i HOME="$HOME" USER="${USER:-user}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    MTS_BUILD_ENV=1 MTS_JOBS="${MTS_JOBS:-2}" MTS_WORKERS="${MTS_WORKERS:-1}" \
    MTS_LIVOX_HARDWARE="${MTS_LIVOX_HARDWARE:-OFF}" /bin/bash "$0" "$@"
fi
source /opt/ros/humble/setup.bash
if [[ -f install/local_setup.bash ]]; then source install/local_setup.bash; fi
set -u
export CMAKE_BUILD_PARALLEL_LEVEL="$MTS_JOBS" MAKEFLAGS="-j$MTS_JOBS"
prefix="$root/build/vendor"
packages=(interface rm_interfaces usb_can_transport can_control can_twist nav_plan
  livox_ros_driver2 fastlio2 localizer pgo ros2_livox_simulation rm_bnrobot_function
  rm_bnrobot_nav rm_bnrobot_sim rm_mts_map rm_semantic_memory rm_semantic_navigation
  rm_visual_perception rm_task_agent real_bringup sim_bringup)
if (( $# )); then
  # Resolve the in-workspace dependencies before deciding whether vendor builds are needed.
  available=$(/usr/bin/colcon list --base-paths src --names-only)
  for requested in "$@"; do
    grep -Fxq -- "$requested" <<< "$available" || { echo "Unknown package: $requested" >&2; exit 2; }
  done
  resolved=$(/usr/bin/colcon list --base-paths src --packages-up-to "$@" --names-only)
  mapfile -t packages <<< "$resolved"
fi
mkdir -p build && touch build/COLCON_IGNORE
function build_mts_dependency() {
  local dep="$1"
  shift
  cmake -S "third_party/$dep" -B "build/vendor-$dep" -DCMAKE_INSTALL_PREFIX="$prefix" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON "$@"
  cmake --build "build/vendor-$dep" --target install -j "$MTS_JOBS"
}
if [[ " ${packages[*]} " == *" fastlio2 "* ]]; then
  build_mts_dependency Sophus -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF -DSOPHUS_USE_BASIC_LOGGING=ON
fi
if [[ " ${packages[*]} " == *" pgo "* || " ${packages[*]} " == *" hba "* ]]; then
  build_mts_dependency gtsam -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
    -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_WITH_TBB=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON \
    -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_BUILD_WITH_CCACHE=OFF -DGTSAM_BUILD_PYTHON=OFF
fi
export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
exec /usr/bin/colcon build --base-paths src --parallel-workers "$MTS_WORKERS" --executor parallel \
  --packages-select "${packages[@]}" --symlink-install --cmake-args --no-warn-unused-cli \
  "-DGTSAM_DIR=$prefix/lib/cmake/GTSAM" "-DSophus_DIR=$prefix/share/sophus/cmake" \
  "-DMTS_LIVOX_HARDWARE=$MTS_LIVOX_HARDWARE" -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DProtobuf_PROTOC_EXECUTABLE=/usr/bin/protoc
