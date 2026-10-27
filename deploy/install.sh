#!/bin/bash
# Install MediaMTX + the PiCrawler camera service and start them on boot.
#
# Usage (from the repo root):
#   cargo build --release
#   sudo deploy/install.sh
set -euo pipefail

MEDIAMTX_VERSION=v1.21.2
MEDIAMTX_SHA256=180a235374a548d9133cdd5e20f5dbd8b01317be1c86e0d7e66df585dc42ed6f

DEPLOY="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$DEPLOY")"
BIN="$REPO/target/release/rob314-picrawler"
RUN_AS="${SUDO_USER:-}"

die() { echo "error: $*" >&2; exit 1; }

[ "$(id -u)" -eq 0 ] || die "run with sudo: sudo deploy/install.sh"
[ -n "$RUN_AS" ] && [ "$RUN_AS" != root ] || die "run via sudo from your normal user, so the camera service runs as that user"
[ "$(uname -m)" = aarch64 ] || die "expected a 64-bit Raspberry Pi OS (aarch64), got $(uname -m)"
[ -x "$BIN" ] || die "$BIN not found; run 'cargo build --release' first (as $RUN_AS, not root)"
command -v rpicam-vid >/dev/null || die "rpicam-vid not found (sudo apt install rpicam-apps)"
command -v ffmpeg >/dev/null || die "ffmpeg not found (sudo apt install ffmpeg)"
id -nG "$RUN_AS" | grep -qw video || echo "warning: $RUN_AS is not in the video group; the unit adds it, but check camera access"

echo "== MediaMTX $MEDIAMTX_VERSION"
if /usr/local/bin/mediamtx --help 2>/dev/null | grep -q "MediaMTX $MEDIAMTX_VERSION,"; then
    echo "already installed"
else
    tmp="$(mktemp -d)"
    trap 'rm -rf "$tmp"' EXIT
    tarball="mediamtx_${MEDIAMTX_VERSION}_linux_arm64.tar.gz"
    curl -fsSL -o "$tmp/$tarball" \
        "https://github.com/bluenviron/mediamtx/releases/download/$MEDIAMTX_VERSION/$tarball"
    echo "$MEDIAMTX_SHA256  $tmp/$tarball" | sha256sum -c --quiet || die "MediaMTX checksum mismatch"
    tar -xzf "$tmp/$tarball" -C "$tmp" mediamtx
    install -m 0755 "$tmp/mediamtx" /usr/local/bin/mediamtx
fi
install -D -m 0644 "$DEPLOY/mediamtx.yml" /usr/local/etc/mediamtx.yml

echo "== rob314-picrawler"
install -m 0755 "$BIN" /usr/local/bin/rob314-picrawler

echo "== settings"
# sha256 of settings files shipped by earlier versions; an unedited one is safe to replace.
OLD_SETTINGS_SHA256=(
    fd45410ecf74f7793f1c21852b7ac9a359a9511b81f532609206116fff34b140  # 4k default
)
settings=/etc/default/picrawler-camera
if [ -e "$settings" ]; then
    current="$(sha256sum < "$settings" | cut -d' ' -f1)"
    if printf '%s\n' "${OLD_SETTINGS_SHA256[@]}" | grep -qx "$current"; then
        echo "updating unedited $settings to the new defaults"
        install -m 0644 "$DEPLOY/picrawler-camera.env" "$settings"
    elif ! cmp -s "$DEPLOY/picrawler-camera.env" "$settings"; then
        echo "keeping your edited $settings (new defaults are in deploy/picrawler-camera.env)"
    fi
else
    install -m 0644 "$DEPLOY/picrawler-camera.env" "$settings"
fi

echo "== systemd units (camera service runs as $RUN_AS)"
install -m 0644 "$DEPLOY/mediamtx.service" /etc/systemd/system/mediamtx.service
sed "s/@USER@/$RUN_AS/" "$DEPLOY/picrawler-camera.service" > /etc/systemd/system/picrawler-camera.service
chmod 0644 /etc/systemd/system/picrawler-camera.service
systemctl daemon-reload
systemctl enable mediamtx.service picrawler-camera.service
systemctl restart mediamtx.service
systemctl restart picrawler-camera.service

sleep 5
systemctl --no-pager --lines=5 status mediamtx.service picrawler-camera.service || true
host="$(hostname)"
echo
echo "Done. Watch the camera at http://$host:8889/cam (or http://$host.local:8889/cam)."
echo "Logs: journalctl -u picrawler-camera -f"
