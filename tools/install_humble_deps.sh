#!/bin/bash
# On Ubuntu Jammy with the ROS 2 apt repository already configured.
set -euo pipefail
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]] || { echo "Requires Ubuntu 22.04" >&2; exit 1; }
deps=(git build-essential cmake pkg-config python3-colcon-common-extensions
  libboost-all-dev libeigen3-dev libpcl-dev libyaml-cpp-dev libusb-1.0-0-dev
  libopencv-dev libprotobuf-dev protobuf-compiler libapr1-dev qtbase5-dev
  gazebo libgazebo-dev python3-pyqt5 python3-opencv python3-pil
  python3-numpy python3-scipy python3-matplotlib python3-yaml python3.10-venv
  ros-humble-desktop ros-humble-ament-cmake-auto ros-humble-ament-cmake-python
  ros-humble-ament-lint-auto ros-humble-ament-lint-common
  ros-humble-gazebo-ros-pkgs ros-humble-pcl-conversions ros-humble-pcl-ros
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller
  ros-humble-nav2-smac-planner ros-humble-nav2-simple-commander
  ros-humble-pointcloud-to-laserscan ros-humble-slam-toolbox
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-tf2-geometry-msgs
  ros-humble-diagnostic-updater ros-humble-bondcpp ros-humble-sensor-msgs-py)
if [[ ${1:-} == --check ]]; then
  missing=0
  for dep in "${deps[@]}"; do
    if [[ $(dpkg-query -W -f='${Status}' "$dep" 2>/dev/null || :) != "install ok installed" ]]; then
      echo "Missing package or metapackage: $dep"
      missing=1
    fi
  done
  exit "$missing"
fi
sudo apt-get update
sudo apt-get install "${deps[@]}"
