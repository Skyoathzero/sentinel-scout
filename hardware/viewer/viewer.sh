#!/usr/bin/env bash
set -euo pipefail

PI_HOST="${SENTINEL_PI_HOST:-orangepi4pro}"
PI_DIR=/home/orangepi/sentinel-viewer
VIEWER_PORT=8765
LOCAL_PORT="${SENTINEL_VIEWER_LOCAL_PORT:-8791}"
VIEWER_URL="http://127.0.0.1:${LOCAL_PORT}/"
PI_WORKSPACE=/home/orangepi/sentinel-scout-hardware
LIDAR_UNIT=sentinel-lidar
IMU_UNIT=sentinel-imu
VIEWER_UNIT=sentinel-sensor-viewer
LIDAR_PORT=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
ROS_ENV=(--setenv=ROS_DOMAIN_ID=42 --setenv=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
SSH_OPTIONS=(-o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=3 -o ServerAliveCountMax=3)
SSH_ATTEMPTS=8
HERE="$(cd "$(dirname "$0")" && pwd)"

log() { printf '[viewer] %s\n' "$*"; }

on_pi() {
  local attempt
  for attempt in $(seq 1 "$SSH_ATTEMPTS"); do
    if ssh "${SSH_OPTIONS[@]}" "$PI_HOST" "$@"; then return 0; fi
    log "the Pi did not answer (try $attempt of $SSH_ATTEMPTS)"
    sleep 2
  done
  return 1
}

deploy() {
  local attempt
  for attempt in $(seq 1 "$SSH_ATTEMPTS"); do
    if rsync -a -e "ssh ${SSH_OPTIONS[*]}" \
      "$HERE/sensor_viewer.py" "$HERE/viewer.html" \
      "$PI_HOST:$PI_DIR/"; then return 0; fi
    log "copy to the Pi failed (try $attempt of $SSH_ATTEMPTS)"
    sleep 2
  done
  return 1
}

start_units() {
  on_pi "mkdir -p $PI_DIR"
  deploy
  on_pi "
    systemctl --user is-active --quiet $LIDAR_UNIT || systemd-run --user --unit=$LIDAR_UNIT --collect ${ROS_ENV[*]} \
      /bin/bash -c 'source /opt/ros/lyrical/setup.bash && source /home/orangepi/sllidar_ws/install/setup.bash && exec ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=$LIDAR_PORT'
    systemctl --user is-active --quiet $IMU_UNIT || systemd-run --user --unit=$IMU_UNIT --collect ${ROS_ENV[*]} \
      /bin/bash -c 'source /opt/ros/lyrical/setup.bash && source $PI_WORKSPACE/install/setup.bash && exec ros2 launch sentinel_imu imu.launch.py'
    systemctl --user stop $VIEWER_UNIT 2>/dev/null || true
    systemd-run --user --unit=$VIEWER_UNIT --collect ${ROS_ENV[*]} \
      /bin/bash -c 'source /opt/ros/lyrical/setup.bash && exec python3 -u $PI_DIR/sensor_viewer.py --port $VIEWER_PORT'
  "
  log "LiDAR driver, IMU node and viewer started on the Pi"
}

stop_units() {
  on_pi "systemctl --user stop $VIEWER_UNIT $IMU_UNIT $LIDAR_UNIT 2>/dev/null; true"
  log "LiDAR driver, IMU node and viewer stopped on the Pi"
}

status() {
  on_pi "
    for unit in $LIDAR_UNIT $IMU_UNIT $VIEWER_UNIT; do printf '%s: %s\n' \$unit \"\$(systemctl --user is-active \$unit)\"; done
    curl -s --max-time 3 http://127.0.0.1:$VIEWER_PORT/state || echo 'viewer not answering'
    echo
  "
}

watch() {
  log "opening $VIEWER_URL (Ctrl-C closes the tunnel; the sensors keep running until '$0 stop')"
  (sleep 3; open "$VIEWER_URL" 2>/dev/null || true) &
  while true; do
    ssh "${SSH_OPTIONS[@]}" -o ExitOnForwardFailure=yes -NT \
      -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${VIEWER_PORT}" "$PI_HOST" || true
    log "tunnel dropped; reconnecting in 2 s"
    sleep 2
  done
}

usage() {
  cat <<USAGE
Usage: viewer.sh [start|watch|stop|status]
  (no argument)  start, then watch
  start          copy the viewer to the Pi and start the LiDAR driver, the IMU node and the viewer there
                 (the IMU node comes from the built workspace: tools/orangepi sync-layout, build-layout)
  watch          keep an SSH tunnel open and show $VIEWER_URL in the browser
  stop           stop the LiDAR driver, the IMU node and the viewer on the Pi
  status         show whether all three are running and one snapshot of the live data
The LiDAR head spins while the driver runs: keep it clear.
USAGE
}

case "${1:-all}" in
  all) start_units; watch ;;
  start) start_units ;;
  watch) watch ;;
  stop) stop_units ;;
  status) status ;;
  -h|--help) usage ;;
  *) usage; exit 1 ;;
esac
