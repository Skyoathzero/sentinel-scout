#!/usr/bin/env bash
set -euo pipefail
shopt -s nullglob

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
board=esp32:esp32:esp32doit-devkit-v1
sketch="$here/sentinel_motor"
port="${1:-}"

if [[ $port == -h || $port == --help ]]; then
  echo 'Usage: flash_usb.sh [serial port]'
  echo 'Flashes the sentinel_motor firmware to an ESP32 plugged into this computer by USB.'
  echo 'Battery off, wheels off the ground. The port is found by itself when only one ESP32 is plugged in.'
  exit 0
fi

if [[ -z $port ]]; then
  candidates=(/dev/cu.usbserial-* /dev/cu.SLAB_USBtoUART* /dev/serial/by-path/*ehci1*1.3*)
  if (( ${#candidates[@]} == 0 )); then
    echo 'No ESP32 serial port found. Plug the ESP32 into this computer by USB (a data cable, not a charge-only one).' >&2
    exit 1
  fi
  if (( ${#candidates[@]} > 1 )); then
    printf 'More than one serial port found; pass the ESP32 port as the first argument:\n' >&2
    printf '  %s\n' "${candidates[@]}" >&2
    exit 1
  fi
  port=${candidates[0]}
fi

echo "Compiling $sketch for $board"
arduino-cli compile --fqbn "$board" "$sketch"
echo "Uploading to $port (battery off)"
arduino-cli upload --fqbn "$board" --port "$port" "$sketch"
echo 'Checking that the controller answers and starts disarmed'
"$here/motor_cli.py" --port "$port" status
