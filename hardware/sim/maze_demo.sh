#!/usr/bin/env bash
set -euo pipefail

PI_HOST="${SENTINEL_PI_HOST:-orangepi4pro}"
PI_WORKSPACE=/home/orangepi/sentinel-scout-hardware
UNIT=sentinel-maze-demo
VIEWER_PORT=8766
LOCAL_PORT="${SENTINEL_MAZE_LOCAL_PORT:-8792}"
VIEWER_URL="http://127.0.0.1:${LOCAL_PORT}/"
SSH_OPTIONS=(-o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=3 -o ServerAliveCountMax=3)
SSH_ATTEMPTS=8

log() { printf '[maze] %s\n' "$*"; }

on_pi() {
  local attempt
  for attempt in $(seq 1 "$SSH_ATTEMPTS"); do
    if ssh "${SSH_OPTIONS[@]}" "$PI_HOST" "$@"; then return 0; fi
    log "the Pi did not answer (try $attempt of $SSH_ATTEMPTS)"
    sleep 2
  done
  return 1
}

start() {
  local mirror="$1" seed="$2"
  on_pi "bash $PI_WORKSPACE/hardware/sim/run_on_pi.sh $mirror $seed"
  log "maze run started on the Pi (mirror=$mirror, seed=$seed)"
}

stop() {
  on_pi "systemctl --user stop $UNIT 2>/dev/null; true"
  log "maze run stopped on the Pi; the motor controller disarms itself within 0.5 s"
}

status() {
  on_pi "
    printf '%s: %s\n' $UNIT \"\$(systemctl --user is-active $UNIT)\"
    curl -s --max-time 3 http://127.0.0.1:$VIEWER_PORT/state || echo 'viewer not answering'
    echo
  "
}

control() {
  local body="${2:-}"
  [[ -n $body ]] || body='{}'
  ssh "${SSH_OPTIONS[@]}" "$PI_HOST" \
    "curl -s --max-time 3 -X POST -H 'Content-Type: application/json' --data-binary @- http://127.0.0.1:$VIEWER_PORT/control/$1; echo" <<<"$body"
}

logs() {
  on_pi "journalctl --user -u $UNIT -n ${1:-60} --no-pager -o cat"
}

tunnel() {
  while true; do
    ssh "${SSH_OPTIONS[@]}" -o ExitOnForwardFailure=yes -NT \
      -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${VIEWER_PORT}" "$PI_HOST" || true
    log "tunnel dropped; reconnecting in 2 s"
    sleep 2
  done
}

watch() {
  log "opening $VIEWER_URL (Ctrl-C closes the tunnel; the run continues until '$0 stop')"
  (sleep 3; open "$VIEWER_URL" 2>/dev/null || true) &
  tunnel
}

record() {
  node "$(cd "$(dirname "$0")" && pwd)/record_viewer.mjs" "$VIEWER_URL" "$1"
}

usage() {
  cat <<USAGE
Usage: maze_demo.sh <command>
  start [seed]         start the simulated maze run on the Pi, motors untouched
  start-mirror [seed]  the same, plus the motor mirror (disarmed until 'arm'); wheels off the ground
  watch                keep an SSH tunnel open and show $VIEWER_URL in the browser
  tunnel               keep the SSH tunnel open without opening the browser
  explore | pause      let the explorer drive, or hold it
  arm | disarm         arm the real motors so they follow the simulated wheels, or stop them
  speed <1.0-3.0>      how many times faster than the simulated wheels the real wheels turn
  record <file.mp4>    record the viewer until the maze is fully explored (needs 'watch' running, Chrome and ffmpeg)
  status | logs [n]    one snapshot of the run, or the last n log lines
  stop                 stop everything on the Pi
USAGE
}

case "${1:-help}" in
  start) start false "${2:-7}" ;;
  start-mirror) start true "${2:-7}" ;;
  watch) watch ;;
  tunnel) tunnel ;;
  explore) control explore ;;
  pause) control pause ;;
  arm) control arm ;;
  disarm) control stop ;;
  speed) control gain "{\"value\": ${2:?give a factor from 1.0 to 3.0}}" ;;
  status) status ;;
  logs) logs "${2:-60}" ;;
  record) record "${2:?give an output file, for example maze-run.mp4}" ;;
  stop) stop ;;
  -h|--help|help) usage ;;
  *) usage; exit 1 ;;
esac
