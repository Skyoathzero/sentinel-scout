#!/usr/bin/env bash
set -eo pipefail
root=/home/orangepi/sentinel-scout-hardware
source /opt/ros/lyrical/setup.bash
for upstream_workspace in /home/orangepi/sllidar_ws /home/orangepi/robot_localization_ws; do
  if [ -f "$upstream_workspace/install/setup.bash" ]; then source "$upstream_workspace/install/setup.bash"; fi
done
packages=(sentinel_serial sentinel_description sentinel_control sentinel_localization sentinel_navigation sentinel_imu sentinel_gas sentinel_tether sentinel_tether_planner sentinel_mission sentinel_bringup sentinel_sim)

case "${1:-}" in
  build)
    exec 9>"$root/.build.lock"
    flock -n 9 || { echo 'Another workspace build is already running.' >&2; exit 1; }
    cd "$root"
    colcon --log-base "$root/log" build --base-paths "$root/src" \
      --packages-select "${packages[@]}" --build-base "$root/build" \
      --install-base "$root/install" --executor sequential \
      --event-handlers console_direct+
    ;;
  check)
    source "$root/install/setup.bash"
    for package in "${packages[@]}"; do
      ros2 pkg prefix "$package"
    done
    ros2 pkg executables sentinel_serial
    ros2 pkg executables sentinel_imu
    ros2 pkg executables sentinel_mission
    ros2 pkg executables sentinel_gas
    ros2 pkg executables sentinel_tether
    ros2 pkg executables sentinel_sim
    ros2 launch sentinel_sim maze_demo.launch.py --show-args
    grep -q 'sentinel_tether_planner::TetherAwarePlanner' "$(ros2 pkg prefix --share sentinel_tether_planner)/tether_planner_plugin.xml"
    [ -f "$(ros2 pkg prefix sentinel_tether_planner)/lib/libsentinel_tether_planner.so" ]
    ros2 launch sentinel_bringup bench.launch.py --show-args
    ros2 launch sentinel_bringup bench.launch.py
    ros2 launch sentinel_bringup robot.launch.py --show-args
    fusion_prefix=$(ros2 pkg prefix robot_localization)
    [ "$fusion_prefix" = /home/orangepi/robot_localization_ws/install/robot_localization ] || {
      echo "robot_localization comes from $fusion_prefix, not from the pinned source build." >&2; exit 1; }
    fusion_exit=0
    timeout 3 "$fusion_prefix/lib/robot_localization/ekf_node" >/dev/null 2>&1 || fusion_exit=$?
    [ "$fusion_exit" -eq 124 ] || { echo "ekf_node stopped by itself with exit code $fusion_exit." >&2; exit 1; }
    model=$(ros2 pkg prefix --share sentinel_description)/urdf/sentinel.urdf.xacro
    frames=$(xacro "$model" | grep -c '<link name=')
    [ "$frames" -eq 8 ] || { echo "The model has $frames links, expected 8." >&2; exit 1; }
    for config in sentinel_navigation/config/slam.yaml sentinel_navigation/config/nav2.yaml \
                  sentinel_navigation/config/explore.yaml sentinel_localization/config/ekf.yaml \
                  sentinel_description/config/mounts.yaml sentinel_bringup/config/ports.yaml; do
      package=${config%%/*}
      python3 -c 'import sys, yaml; assert yaml.safe_load(open(sys.argv[1]))' \
        "$(ros2 pkg prefix --share "$package")/${config#*/}"
    done
    echo 'Package discovery, executable registration, safe default launch, launch arguments, model and parameter files passed.'
    ;;
  *) echo 'Usage: ros-layout.sh {build|check}' >&2; exit 2 ;;
esac
