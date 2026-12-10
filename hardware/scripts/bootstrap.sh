#!/usr/bin/env bash
# Native base, Nav2 and headless SLAM build dependencies. No ESP SDK or simulator.
set -euo pipefail
source /etc/os-release
case "$ID:$VERSION_ID:$(uname -m)" in
  ubuntu:26.04:aarch64) distro=lyrical; codename=resolute ;;
  *) echo 'Check ROS support for this OS/architecture before installing.' >&2; exit 1 ;;
esac

packages=(
  git rsync build-essential cmake
  python3-colcon-common-extensions python3-rosdep python3-serial
  "ros-$distro-ros-base"
  "ros-$distro-controller-manager"
  "ros-$distro-joint-state-broadcaster"
  "ros-$distro-robot-state-publisher"
  "ros-$distro-xacro"
  "ros-$distro-nav2-controller"
  "ros-$distro-nav2-planner"
  "ros-$distro-nav2-bt-navigator"
  "ros-$distro-nav2-behaviors"
  "ros-$distro-nav2-lifecycle-manager"
  "ros-$distro-nav2-navfn-planner"
  "ros-$distro-dwb-core"
  "ros-$distro-dwb-critics"
  "ros-$distro-dwb-plugins"
  "ros-$distro-nav2-map-server"
  "ros-$distro-nav2-amcl"
  "ros-$distro-map-msgs"
  "ros-$distro-bondcpp"
  "ros-$distro-interactive-markers"
  "ros-$distro-tf2-geometry-msgs"
  "ros-$distro-tf2-sensor-msgs"
  "ros-$distro-rclcpp-components"
  "ros-$distro-message-filters"
  "ros-$distro-rosidl-default-generators"
  "ros-$distro-rosidl-default-runtime"
  pkg-config libeigen3-dev libsuitesparse-dev libceres-dev liblapack-dev
  libboost-filesystem-dev libboost-serialization-dev libboost-thread-dev libtbb-dev
)

require_root() {
  if [[ $EUID != 0 ]]; then
    echo 'Run this action with sudo on the Pi.' >&2
    exit 1
  fi
}

case "${1:---plan}" in
  --configure-apt)
    require_root
    package_file=$(mktemp /tmp/sentinel-ros-source.XXXXXX.deb)
    trap 'rm -f -- "$package_file"' EXIT
    curl --fail --location --silent --show-error \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.${codename}_all.deb" \
      -o "$package_file"
    dpkg -i "$package_file"
    apt-get update -o APT::Update::Error-Mode=any
    ;;
  --plan|--install)
    plan=$(mktemp)
    trap 'rm -f -- "$plan"' EXIT
    apt-get --simulate --no-install-recommends install "${packages[@]}" > "$plan"
    if grep -E '^Inst (gazebo|libgazebo|gz-|libgz-|ignition-|libignition-|ros-[^ ]*-(rviz|ros-gz|gz-ros2|gazebo|gz-(sim|sensors|rendering|physics|gui|transport|msgs)))' "$plan"; then
      echo 'Dependency plan includes simulation/visualization; refusing installation.' >&2
      exit 1
    fi
    if [[ ${1:---plan} == --plan ]]; then
      cat "$plan"
    else
      require_root
      apt-get install --yes --no-install-recommends "${packages[@]}"
      if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
        rosdep init
      fi
      echo "Run rosdep update --rosdistro=$distro as orangepi, not root."
    fi
    ;;
  *) echo 'Usage: bootstrap.sh {--configure-apt|--plan|--install}' >&2; exit 2 ;;
esac
