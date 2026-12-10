#!/usr/bin/env bash
set -euo pipefail

mirror="${1:-}"
seed="${2:-}"
workspace=/home/orangepi/sentinel-scout-hardware
unit=sentinel-maze-demo

if [[ $mirror != true && $mirror != false ]] || ! [[ $seed =~ ^[0-9]{1,6}$ ]]; then
  echo 'Usage: run_on_pi.sh <true|false: mirror the wheels to the real motors> <seed 0-999999>' >&2
  exit 2
fi

systemctl --user stop "$unit" 2>/dev/null || true
systemctl --user reset-failed "$unit" 2>/dev/null || true
systemd-run --user --unit="$unit" --collect \
  --setenv=ROS_DOMAIN_ID=42 --setenv=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  /bin/bash -c "source $workspace/hardware/scripts/ros-env.sh && exec ros2 launch sentinel_sim maze_demo.launch.py mirror:=$mirror seed:=$seed"
