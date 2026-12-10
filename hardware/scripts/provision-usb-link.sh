#!/usr/bin/env bash
set -euo pipefail

ROLE_FILE=/sys/devices/platform/soc@3000000/10.usbc0/otg_role
GADGET=/sys/kernel/config/usb_gadget/sentinel
FUNCTION=ncm.usb0
INTERFACE=usb0
CONNECTION=sentinel-usb-link
PI_ADDRESS=10.55.0.1
PREFIX=24
PI_SIDE_MAC=02:53:53:00:00:01
LAPTOP_SIDE_MAC=02:53:53:00:00:02
LINUX_FOUNDATION_VENDOR=0x1d6b
ETHERNET_GADGET_PRODUCT=0x0104
INSTALLED_SCRIPT=/usr/local/sbin/sentinel-usb-link
UNIT=/etc/systemd/system/sentinel-usb-link.service
INTERFACE_WAIT_SECONDS=5

log() { printf '[usb-link] %s\n' "$*"; }
die() { printf '[usb-link] ERROR: %s\n' "$*" >&2; exit 1; }

need_root() { [ "$(id -u)" -eq 0 ] || die "needs root; run with sudo"; }

gadget_up() {
  [ -w "$ROLE_FILE" ] || die "this board has no switchable USB port at $ROLE_FILE"
  [ -d /sys/kernel/config/usb_gadget ] || mount -t configfs none /sys/kernel/config
  echo usb_device > "$ROLE_FILE"
  if [ ! -d "$GADGET" ]; then
    mkdir "$GADGET"
    echo "$LINUX_FOUNDATION_VENDOR" > "$GADGET/idVendor"
    echo "$ETHERNET_GADGET_PRODUCT" > "$GADGET/idProduct"
    mkdir "$GADGET/strings/0x409"
    echo sentinel-scout > "$GADGET/strings/0x409/serialnumber"
    echo 'Sentinel Scout' > "$GADGET/strings/0x409/manufacturer"
    echo 'Orange Pi USB link' > "$GADGET/strings/0x409/product"
    mkdir "$GADGET/functions/$FUNCTION"
    echo "$PI_SIDE_MAC" > "$GADGET/functions/$FUNCTION/dev_addr"
    echo "$LAPTOP_SIDE_MAC" > "$GADGET/functions/$FUNCTION/host_addr"
    mkdir "$GADGET/configs/c.1"
    mkdir "$GADGET/configs/c.1/strings/0x409"
    echo 'Network link' > "$GADGET/configs/c.1/strings/0x409/configuration"
    ln -s "$GADGET/functions/$FUNCTION" "$GADGET/configs/c.1/$FUNCTION"
  fi
  if [ -z "$(cat "$GADGET/UDC")" ]; then
    controller=$(ls /sys/class/udc | head -n 1)
    [ -n "$controller" ] || die "no USB device controller is available"
    echo "$controller" > "$GADGET/UDC"
  fi
  for _ in $(seq 1 "$INTERFACE_WAIT_SECONDS"); do
    [ -d "/sys/class/net/$INTERFACE" ] && break
    sleep 1
  done
  [ -d "/sys/class/net/$INTERFACE" ] || die "$INTERFACE did not appear"
  log "blue USB port is now a network device ($INTERFACE). Its 5 V output and the host role are off."
}

gadget_down() {
  if [ -d "$GADGET" ]; then
    echo '' > "$GADGET/UDC" 2>/dev/null || true
    rm -f "$GADGET/configs/c.1/$FUNCTION"
    rmdir "$GADGET/configs/c.1/strings/0x409" "$GADGET/configs/c.1" "$GADGET/functions/$FUNCTION" "$GADGET/strings/0x409" "$GADGET"
  fi
  echo usb_host > "$ROLE_FILE"
  log "blue USB port is a normal host port again"
}

network_profile() {
  if nmcli -t -f NAME connection show | grep -qx "$CONNECTION"; then
    return
  fi
  nmcli connection add type ethernet ifname "$INTERFACE" con-name "$CONNECTION" \
    ipv4.method shared ipv4.addresses "$PI_ADDRESS/$PREFIX" ipv6.method link-local \
    connection.autoconnect yes connection.mdns yes >/dev/null
  log "added the network profile $CONNECTION: the Pi is $PI_ADDRESS and hands the laptop an address"
}

show_status() {
  log "port role: $(cat "$ROLE_FILE")"
  log "gadget: $([ -d "$GADGET" ] && cat "$GADGET/UDC" || echo none)"
  ip -br addr show "$INTERFACE" 2>/dev/null || log "$INTERFACE is not present"
  systemctl is-enabled sentinel-usb-link.service 2>/dev/null | sed 's/^/[usb-link] at boot: /' || true
}

case "${1:-}" in
  up) need_root; gadget_up ;;
  down) need_root; gadget_down ;;
  try)
    need_root
    gadget_up
    show_status
    gadget_down
    ;;
  apply)
    need_root
    install -m 0755 "$0" "$INSTALLED_SCRIPT"
    printf '%s\n' '[Unit]' 'Description=Sentinel Scout USB network link on the blue USB port' 'After=NetworkManager.service' '' \
      '[Service]' 'Type=oneshot' 'RemainAfterExit=yes' "ExecStart=$INSTALLED_SCRIPT up" "ExecStop=$INSTALLED_SCRIPT down" '' \
      '[Install]' 'WantedBy=multi-user.target' > "$UNIT"
    systemctl daemon-reload
    network_profile
    systemctl enable --now sentinel-usb-link.service
    show_status
    log "on the laptop: ssh orangepi@$PI_ADDRESS"
    ;;
  remove)
    need_root
    systemctl disable --now sentinel-usb-link.service 2>/dev/null || true
    rm -f "$UNIT" "$INSTALLED_SCRIPT"
    systemctl daemon-reload
    nmcli connection delete "$CONNECTION" 2>/dev/null || true
    gadget_down
    ;;
  status) show_status ;;
  *)
    cat <<USAGE
Usage: provision-usb-link.sh {try|apply|remove|status}
Turns the Orange Pi's blue USB-A port into a network link to a laptop (SSH at $PI_ADDRESS).
  try     switch the port over, report, and switch it back; nothing is kept
  apply   keep it that way from every boot; anything plugged into the blue port (the LiDAR) must move
  remove  undo apply
  status  show the port role and the link
The laptop end needs a USB-A plug to USB-A plug cable (through a USB-C adapter or dock on a Mac).
The Pi's USB-C socket only takes power and cannot carry this link.
USAGE
    exit 2
    ;;
esac
