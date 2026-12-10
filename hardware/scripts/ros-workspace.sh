#!/usr/bin/env bash
# Native navigation build. Motor control has no source or build target yet.
set -eo pipefail
root=/home/orangepi/sentinel-scout-hardware
release=$(readlink -f "$root/current")
revision=$(basename "$release")
cd "$release"
sha256sum --quiet -c SHA256SUMS

source /etc/os-release
case "$ID:$VERSION_ID:$(uname -m)" in
  ubuntu:26.04:aarch64) distro=lyrical ;;
  *) echo 'Unsupported OS/architecture; inspect compatibility before building.' >&2; exit 1 ;;
esac
source "/opt/ros/$distro/setup.bash"
cd "$root"
packages=(explore_lite_msgs explore_lite slam_toolbox sentinel_navigation)

case "${1:-}" in
  build)
    exec 9>"$root/.build.lock"
    flock -n 9 || { echo 'Another native build is already running.' >&2; exit 1; }
    rm -f "$root/BUILT_REVISION"
    export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
    export MAKEFLAGS=${MAKEFLAGS:--j${CMAKE_BUILD_PARALLEL_LEVEL}}
    # A stable generated source path keeps new Git revisions from invalidating
    # every C++ include path. Canonical snapshots remain immutable.
    mkdir -p "$root/build-source"
    rsync -a --delete --checksum "$release/source/src/" "$root/build-source/"
    colcon --log-base "$root/log" build \
      --base-paths "$root/build-source/sentinel_navigation" \
        "$root/build-source/m-explore-ros2/explore" \
        "$root/build-source/m-explore-ros2/explore_lite_msgs" \
        "$root/build-source/slam_toolbox" \
      --packages-select "${packages[@]}" \
      --build-base "$root/build" --install-base "$root/install" \
      --executor sequential --event-handlers console_direct+ --cmake-clean-cache \
      --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20
    printf '%s\n' "$revision" > "$root/BUILT_REVISION"
    ;;
  check)
    if [[ ! -f "$root/BUILT_REVISION" || $(cat "$root/BUILT_REVISION") != "$revision" ]]; then
      echo 'Current source revision has not been built successfully.' >&2
      exit 1
    fi
    source "$root/install/setup.bash"
    for package in "${packages[@]}" nav2_controller nav2_planner nav2_bt_navigator nav2_map_server nav2_amcl; do
      ros2 pkg prefix "$package"
    done
    ros2 pkg executables explore_lite
    ros2 pkg executables slam_toolbox
    python3 -c 'from sentinel_navigation.launch_support import parameter_file; from slam_toolbox.srv import SaveMap; from explore_lite_msgs.msg import ExploreStatus; print("Navigation, SLAM and exploration imports passed; no motor node started.")'
    python3 "$release/source/hardware/scripts/board_inventory.py" --require-no-simulation
    ;;
  *) echo 'Expected build or check.' >&2; exit 2 ;;
esac
