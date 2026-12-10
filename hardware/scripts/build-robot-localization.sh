#!/usr/bin/env bash
set -eo pipefail
workspace=/home/orangepi/robot_localization_ws
upstream=https://github.com/cra-ros-pkg/robot_localization.git
pinned_commit=72067f39c50f147fc067e29eb714eb432e81c762
source_dir="$workspace/src/robot_localization"

source /opt/ros/lyrical/setup.bash
mkdir -p "$workspace/src"
if [ ! -d "$source_dir/.git" ]; then
  git init -q "$source_dir"
  git -C "$source_dir" remote add origin "$upstream"
fi
git -C "$source_dir" fetch -q --depth 1 origin "$pinned_commit"
git -C "$source_dir" checkout -q --detach FETCH_HEAD
[ "$(git -C "$source_dir" rev-parse HEAD)" = "$pinned_commit" ] || { echo 'Fetched source is not the pinned commit.' >&2; exit 1; }

cd "$workspace"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-3}
export MAKEFLAGS=${MAKEFLAGS:--j${CMAKE_BUILD_PARALLEL_LEVEL}}
colcon build --packages-select robot_localization --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source "$workspace/install/setup.bash"
[ "$(ros2 pkg prefix robot_localization)" = "$workspace/install/robot_localization" ] || { echo 'The source build is not the one ROS finds.' >&2; exit 1; }
echo "robot_localization built from $pinned_commit"
