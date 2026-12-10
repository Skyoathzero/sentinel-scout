#!/usr/bin/env bash
set -euo pipefail

CONF_FILE=/etc/NetworkManager/conf.d/zz-sentinel-wifi-powersave-off.conf
NM_POWERSAVE_DISABLE=2
WIFI_INTERFACE="${SENTINEL_WIFI_INTERFACE:-wlan0}"

log() { printf '[provision-wifi-powersave] %s\n' "$*"; }
die() { printf '[provision-wifi-powersave] ERROR: %s\n' "$*" >&2; exit 1; }

[ "$(id -u)" -eq 0 ] || die "needs root; run with sudo"
command -v iw >/dev/null 2>&1 || die "iw is not installed"

wanted=$(printf '[connection]\nwifi.powersave = %s\n' "$NM_POWERSAVE_DISABLE")
if [ -f "$CONF_FILE" ] && [ "$(cat "$CONF_FILE")" = "$wanted" ]; then
  log "$CONF_FILE already in place"
else
  printf '%s\n' "$wanted" > "$CONF_FILE"
  nmcli general reload conf
  log "wrote $CONF_FILE (applies to every Wi-Fi connection from its next activation)"
fi

iw dev "$WIFI_INTERFACE" set power_save off
log "$WIFI_INTERFACE now: $(iw dev "$WIFI_INTERFACE" get power_save)"
