#!/bin/bash
# PiCrawler Wi-Fi hotspot that runs alongside the Pi's normal (internet) Wi-Fi.
#
#   sudo deploy/hotspot.sh install     create and start the hotspot (prints name + password)
#   sudo deploy/hotspot.sh status      show it, including the password and connected devices
#   sudo deploy/hotspot.sh stop        turn it off, and keep it off across reboots
#   sudo deploy/hotspot.sh start       turn it back on (and on at every boot)
#   sudo deploy/hotspot.sh uninstall   remove it; home Wi-Fi is untouched
#
# Once installed, the hotspot is always on: it starts at boot, is re-checked every minute,
# and is never turned off to make way for home Wi-Fi; only stop/uninstall turn it off.
#
# Options for install (environment variables):
#   HOTSPOT_SSID=PiCrawler   HOTSPOT_PASSWORD=<8-63 chars, generated if unset>
#
# A virtual interface, uap0, shares wlan0's radio and runs the access point. Devices on it
# get 192.168.50.x addresses and internet through the Pi's home Wi-Fi. The radio can only
# use one channel, so the hotspot follows the home network's channel (a brief restart).
set -euo pipefail

CON=picrawler-hotspot
SUBNET_ADDR=192.168.50.1/24
DEPLOY="$(cd "$(dirname "$0")" && pwd)"
HELPER=/usr/local/sbin/picrawler-hotspot
DISPATCHER=/etc/NetworkManager/dispatcher.d/90-picrawler-hotspot
UNIT=/etc/systemd/system/picrawler-uap0.service
WATCH=/etc/systemd/system/picrawler-hotspot-watch

die() { echo "error: $*" >&2; exit 1; }
need_root() { [ "$(id -u)" -eq 0 ] || die "run with sudo: sudo $0 $1"; }
wlan0_connected() { [ "$(nmcli -g GENERAL.STATE device show wlan0 2>/dev/null | cut -d' ' -f1)" = 100 ]; }

install_hotspot() {
    need_root install
    command -v nmcli >/dev/null || die "NetworkManager (nmcli) not found"
    command -v iw >/dev/null || die "iw not found (sudo apt install iw)"
    iw list | grep -q '#{ AP }' || die "this Wi-Fi chip can't run an access point"
    ip link show wlan0 >/dev/null 2>&1 || die "no wlan0"

    local ssid="${HOTSPOT_SSID:-PiCrawler}"
    local password="${HOTSPOT_PASSWORD:-}"
    # Re-installing keeps the current password unless a new one is given.
    if [ -z "$password" ]; then
        password="$(nmcli -s -g 802-11-wireless-security.psk connection show "$CON" 2>/dev/null || true)"
    fi
    if [ -z "$password" ]; then
        password="$(python3 -c "import secrets; a='abcdefghjkmnpqrstuvwxyz23456789'; print('-'.join(''.join(secrets.choice(a) for _ in range(4)) for _ in range(3)))")"
    fi
    [ "${#password}" -ge 8 ] && [ "${#password}" -le 63 ] || die "HOTSPOT_PASSWORD must be 8-63 characters"

    # Start on home Wi-Fi's channel (the radio can't be on two), or 6 if not connected.
    local ch=6 band=bg
    if wlan0_connected; then
        ch="$(iw dev wlan0 info | awk '$1 == "channel" { print $2; exit }')"
        if [ "$ch" -ge 52 ] && [ "$ch" -le 144 ]; then
            die "home Wi-Fi is on DFS channel $ch, which a hotspot can't share. Set the router's 5 GHz channel to 36-48 or 149-165, or use a USB Wi-Fi adapter for the hotspot."
        fi
        [ "$ch" -le 14 ] || band=a
    fi

    # uap0 gets wlan0's MAC with the locally-administered bit set, so the two don't clash.
    local mac first
    mac="$(cat /sys/class/net/wlan0/address)"
    first=$(( 0x${mac%%:*} | 0x02 ))
    mac="$(printf '%02x' "$first"):${mac#*:}"

    echo "== files"
    install -m 0755 "$DEPLOY/picrawler-hotspot" "$HELPER"
    printf '#!/bin/sh\nexec %s dispatch "$1" "$2"\n' "$HELPER" > "$DISPATCHER"
    chmod 0755 "$DISPATCHER"
    sed "s/@MAC@/$mac/" "$DEPLOY/picrawler-uap0.service" > "$UNIT"
    chmod 0644 "$UNIT"
    install -m 0644 "$DEPLOY/picrawler-hotspot-watch.service" "$WATCH.service"
    install -m 0644 "$DEPLOY/picrawler-hotspot-watch.timer" "$WATCH.timer"
    # Units from the earlier version that turned the hotspot off; no longer used.
    systemctl stop picrawler-hotspot-firstrun.service picrawler-hotspot-boot.timer picrawler-hotspot-retry.timer >/dev/null 2>&1 || true
    systemctl daemon-reload
    systemctl enable --now picrawler-uap0.service picrawler-hotspot-watch.timer

    echo "== NetworkManager connection '$CON' (uap0, channel $ch)"
    nmcli connection delete "$CON" >/dev/null 2>&1 || true
    # NetworkManager starts it at boot and keeps retrying forever; the helper keeps the
    # channel in step with home Wi-Fi.
    nmcli connection add type wifi ifname uap0 con-name "$CON" \
        connection.autoconnect yes connection.autoconnect-priority 100 connection.autoconnect-retries 0 \
        ssid "$ssid" mode ap 802-11-wireless.band "$band" 802-11-wireless.channel "$ch" \
        802-11-wireless.powersave 2 \
        ipv4.method shared ipv4.addresses "$SUBNET_ADDR" ipv6.method disabled \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$password" \
        wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp >/dev/null

    local ip="${SUBNET_ADDR%/*}"
    cat <<EOF

  Hotspot:   $ssid
  Password:  $password
  On it:     dashboard  http://$ip:8080/
             camera     http://$ip:8889/cam

Starting it now. If you're connected over Wi-Fi, your session may pause for a few
seconds while the radio sets up the hotspot.
EOF

    "$HELPER" sync || true
    sleep 5
    echo
    status
}

start_hotspot() {
    need_root start
    [ -f "$UNIT" ] || die "not installed (sudo $0 install)"
    systemctl enable --now picrawler-uap0.service picrawler-hotspot-watch.timer
    nmcli connection modify "$CON" connection.autoconnect yes
    "$HELPER" sync || true
    sleep 3
    status
}

stop_hotspot() {
    need_root stop
    [ -f "$UNIT" ] || die "not installed"
    # Disabling the interface keeps it off across reboots, until `start`.
    systemctl disable --now picrawler-hotspot-watch.timer picrawler-uap0.service >/dev/null 2>&1 || true
    nmcli connection modify "$CON" connection.autoconnect no >/dev/null 2>&1 || true
    nmcli connection down "$CON" >/dev/null 2>&1 || true
    echo "Hotspot stopped; it stays off (even after reboot) until: sudo $0 start"
}

status() {
    echo "== hotspot"
    if ! nmcli -t -f NAME connection show | grep -qx "$CON"; then
        echo "not installed (sudo $0 install)"
        return 0
    fi
    local active=no
    nmcli -t -f NAME connection show --active | grep -qx "$CON" && active=yes
    echo "SSID:      $(nmcli -g 802-11-wireless.ssid connection show "$CON")"
    if [ "$(id -u)" -eq 0 ]; then
        echo "Password:  $(nmcli -s -g 802-11-wireless-security.psk connection show "$CON")"
    else
        echo "Password:  (run with sudo to show)"
    fi
    echo "Active:    $active, channel $(nmcli -g 802-11-wireless.channel connection show "$CON")"
    echo "Address:   $(ip -4 -br addr show uap0 2>/dev/null | awk '{print $3}')"
    echo "Clients:   $(iw dev uap0 station dump 2>/dev/null | grep -c '^Station' || true)"
    echo "== home Wi-Fi (wlan0)"
    nmcli -g GENERAL.STATE,GENERAL.CONNECTION device show wlan0 | paste -sd' ' -
    iw dev wlan0 info 2>/dev/null | awk '$1 == "channel" { print "channel " $2 }'
}

uninstall_hotspot() {
    need_root uninstall
    nmcli connection delete "$CON" >/dev/null 2>&1 || true
    rm -f "$DISPATCHER" "$HELPER"
    systemctl stop picrawler-hotspot-firstrun.service picrawler-hotspot-boot.timer picrawler-hotspot-retry.timer >/dev/null 2>&1 || true
    systemctl disable --now picrawler-hotspot-watch.timer picrawler-uap0.service >/dev/null 2>&1 || true
    rm -f "$UNIT" "$WATCH.service" "$WATCH.timer"
    systemctl daemon-reload
    echo "Hotspot removed. Home Wi-Fi was not changed."
}

case "${1:-}" in
    install) install_hotspot ;;
    start) start_hotspot ;;
    stop) stop_hotspot ;;
    status) status ;;
    uninstall) uninstall_hotspot ;;
    *) echo "usage: sudo $0 install|start|stop|status|uninstall" >&2; exit 2 ;;
esac
