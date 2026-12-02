#!/usr/bin/env bash
set -euo pipefail
packages=(
  libcli11-dev python3-colcon-common-extensions
  ros-jazzy-controller-manager ros-jazzy-hardware-interface
  ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller
  ros-jazzy-forward-command-controller ros-jazzy-robot-state-publisher
  ros-jazzy-xacro ros-jazzy-ros2launch ros-jazzy-ros2controlcli
  ros-jazzy-ros2topic
)
sudo -n apt-get install -y --no-install-recommends --no-remove "${packages[@]}"
