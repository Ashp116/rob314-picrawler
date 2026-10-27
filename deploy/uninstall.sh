#!/bin/bash
# Stop and remove the PiCrawler camera service and MediaMTX.
#
# Usage: sudo deploy/uninstall.sh [--keep-settings]
set -euo pipefail

[ "$(id -u)" -eq 0 ] || { echo "error: run with sudo" >&2; exit 1; }
keep_settings=false
[ "${1:-}" = --keep-settings ] && keep_settings=true

systemctl disable --now picrawler-camera.service mediamtx.service 2>/dev/null || true
rm -f /etc/systemd/system/picrawler-camera.service /etc/systemd/system/mediamtx.service
systemctl daemon-reload
systemctl reset-failed picrawler-camera.service mediamtx.service 2>/dev/null || true

rm -f /usr/local/bin/mediamtx /usr/local/etc/mediamtx.yml /usr/local/bin/rob314-picrawler
rm -f /tmp/picrawler-camera.json /tmp/picrawler-camera-overlay.txt
$keep_settings || rm -f /etc/default/picrawler-camera

echo "Removed the camera service and MediaMTX$($keep_settings && echo " (kept /etc/default/picrawler-camera)")."
