#!/usr/bin/env bash
set -euo pipefail

ENV_FILE=/boot/orangepiEnv.txt
OVERLAY_NAME=i2c0
OVERLAY_DTBO=/boot/dtb/allwinner/overlay/sun60i-a733-i2c0.dtbo
IMU_BUS_SOC_ADDRESS=2510000
IMU_I2C_GROUP=i2c
BNO08X_ADDRESSES=(4a 4b)
TARGET_USER="${SUDO_USER:-$USER}"

reboot_required=0
changed=0

log() { printf '[provision-i2c-imu] %s\n' "$*"; }
die() { printf '[provision-i2c-imu] ERROR: %s\n' "$*" >&2; exit 1; }

require_board() {
  source /etc/os-release
  case "$ID:$VERSION_ID:$(uname -m)" in
    ubuntu:26.04:aarch64) : ;;
    *) die "unexpected OS/arch ($ID $VERSION_ID $(uname -m)); verify before provisioning" ;;
  esac
  [ -f "$ENV_FILE" ] || die "missing $ENV_FILE; not an Orange Pi boot environment"
  [ -f "$OVERLAY_DTBO" ] || die "missing overlay $OVERLAY_DTBO"
}

resolve_imu_bus() {
  local dev path
  for dev in /sys/bus/i2c/devices/i2c-*; do
    path=$(readlink -f "$dev")
    case "$path" in
      *"/${IMU_BUS_SOC_ADDRESS}.twi/"*) basename "$dev" | sed 's/i2c-//'; return 0 ;;
    esac
  done
  return 1
}

enable_overlay() {
  local line
  line=$(grep '^overlays=' "$ENV_FILE" || true)
  if printf '%s' "$line" | grep -qw "$OVERLAY_NAME"; then
    log "overlay $OVERLAY_NAME already enabled"
    return 0
  fi
  [ "$(id -u)" -eq 0 ] || die "enabling the overlay needs root; run with sudo"
  cp "$ENV_FILE" "${ENV_FILE}.bak-$(date +%Y%m%d-%H%M%S)-pre-${OVERLAY_NAME}"
  if [ -n "$line" ]; then
    sed -i "s/^overlays=.*/${line}\ ${OVERLAY_NAME}/" "$ENV_FILE"
  else
    printf 'overlays=%s\n' "$OVERLAY_NAME" >> "$ENV_FILE"
  fi
  grep '^overlays=' "$ENV_FILE" | grep -qw "$OVERLAY_NAME" || die "failed to add overlay"
  log "enabled overlay $OVERLAY_NAME in $ENV_FILE"
  changed=1
  reboot_required=1
}

ensure_group() {
  if id -nG "$TARGET_USER" | tr ' ' '\n' | grep -qx "$IMU_I2C_GROUP"; then
    log "user $TARGET_USER already in group $IMU_I2C_GROUP"
    return 0
  fi
  [ "$(id -u)" -eq 0 ] || die "adding $TARGET_USER to $IMU_I2C_GROUP needs root; run with sudo"
  usermod -aG "$IMU_I2C_GROUP" "$TARGET_USER"
  log "added $TARGET_USER to group $IMU_I2C_GROUP (re-login or reboot to take effect)"
  changed=1
  reboot_required=1
}

ensure_tools() {
  if command -v i2cdetect >/dev/null 2>&1; then
    log "i2c-tools already installed"
    return 0
  fi
  [ "$(id -u)" -eq 0 ] || die "installing i2c-tools needs root; run with sudo"
  apt-get update
  apt-get install -y --no-install-recommends i2c-tools
  log "installed i2c-tools"
  changed=1
}

detect_imu() {
  local bus scan found hit
  if ! bus=$(resolve_imu_bus); then
    log "40-pin I2C0 bus (${IMU_BUS_SOC_ADDRESS}.twi) not present yet; reboot after enabling the overlay"
    return 0
  fi
  log "40-pin I2C0 is bus i2c-$bus"
  if ! command -v i2cdetect >/dev/null 2>&1; then
    log "i2c-tools not installed; run with --apply first"
    return 0
  fi
  log "scanning bus $bus:"
  scan=$(i2cdetect -y "$bus" 2>&1 || true)
  printf '%s\n' "$scan"
  found=0
  for hit in "${BNO08X_ADDRESSES[@]}"; do
    if grep -qiw "$hit" <<<"$scan"; then
      log "BNO08x detected at 0x$hit on bus $bus"
      found=1
    fi
  done
  if [ "$found" -eq 0 ]; then
    log "no BNO08x at 0x4a/0x4b. If the IMU is wired and powered: check 3V3/GND, SDA=pin3, SCL=pin5, and PS0/PS1 low for I2C."
  fi
}

usage() {
  cat <<EOF
Usage: provision-i2c-imu.sh [--apply] [--detect] [--reboot]
  --apply    enable the i2c0 overlay, add $TARGET_USER to the $IMU_I2C_GROUP group, install i2c-tools (needs sudo)
  --detect   resolve the 40-pin I2C0 bus and scan for the BNO08x at 0x4a/0x4b
  --reboot   reboot when a change requires it (only with --apply)
  (no flags) same as --apply --detect without rebooting
EOF
}

main() {
  local do_apply=0 do_detect=0 do_reboot=0
  if [ "$#" -eq 0 ]; then do_apply=1; do_detect=1; fi
  for arg in "$@"; do
    case "$arg" in
      --apply) do_apply=1 ;;
      --detect) do_detect=1 ;;
      --reboot) do_reboot=1 ;;
      -h|--help) usage; exit 0 ;;
      *) usage; die "unknown argument: $arg" ;;
    esac
  done
  require_board
  if [ "$do_apply" -eq 1 ]; then
    enable_overlay
    ensure_group
    ensure_tools
  fi
  if [ "$do_detect" -eq 1 ]; then
    detect_imu
  fi
  if [ "$reboot_required" -eq 1 ]; then
    if [ "$do_reboot" -eq 1 ]; then
      log "a change needs a reboot; rebooting now"
      sync
      systemctl reboot
    else
      log "a change needs a reboot before it takes effect; re-run with --reboot or reboot manually, then --detect"
    fi
  elif [ "$changed" -eq 0 ]; then
    log "nothing to do; already provisioned"
  fi
}

main "$@"
