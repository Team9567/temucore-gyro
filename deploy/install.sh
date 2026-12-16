#!/usr/bin/env bash
# Installs the temucore-gyro bridge on a TemuCore. Run on the TemuCore, from a directory
# holding this script, the udev rule, the service file and the built `temucore-gyro-bridge`.
# Safe to re-run to upgrade.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ $EUID -eq 0 ]] || exec sudo "$0" "$@"

bin="$here/temucore-gyro-bridge"
if [[ ! -f $bin ]]; then
    echo "error: $bin is missing; copy the built bridge next to this script" >&2
    exit 1
fi

echo "==> Making / writable (it goes back to read-only on reboot)"
mount -o remount,rw /

# The Limelight image has neither getent nor groupadd, so read /etc/group directly.
if ! grep -q '^dialout:' /etc/group; then
    echo "==> Creating the dialout group"
    if command -v groupadd >/dev/null; then
        groupadd --system dialout
    elif command -v addgroup >/dev/null; then
        addgroup -S dialout
    else
        echo "error: there's no dialout group, and no groupadd or addgroup to create it" >&2
        exit 1
    fi
fi

echo "==> Installing files"
install -m 0755 "$bin" /usr/local/bin/temucore-gyro-bridge
install -m 0644 "$here/99-temucore-gyro.rules" /etc/udev/rules.d/99-temucore-gyro.rules
install -m 0644 "$here/temucore-gyro.service" /etc/systemd/system/temucore-gyro.service

echo "==> Reloading udev"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=add

echo "==> Starting the service"
systemctl daemon-reload
systemctl enable --now temucore-gyro.service
# `enable --now` leaves an already-running old version alone; restart picks up the upgrade.
systemctl restart temucore-gyro.service

echo
if [[ -e /dev/temucore-gyro ]]; then
    echo "Gyro found: /dev/temucore-gyro -> $(readlink -f /dev/temucore-gyro)"
else
    echo "Gyro not plugged in (no /dev/temucore-gyro yet). The service waits for it."
fi
echo "Logs: journalctl -u temucore-gyro -f"
