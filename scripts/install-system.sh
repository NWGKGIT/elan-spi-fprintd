#!/bin/bash
# Installs elan-spi-fprintd binary, modprobe/udev rules, and the fprintd.service
# systemd drop-in override. Does NOT modify PAM (run omarchy-apply-fingerprint-pam
# and omarchy-apply-lock only after verifying real finger matching).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

install -Dm755 "$REPO_DIR/bin/elan-spi-fprintd" /usr/local/bin/elan-spi-fprintd
install -Dm644 "$REPO_DIR/system/modprobe/elan-spidev.conf" /etc/modprobe.d/elan-spidev.conf
install -Dm644 "$REPO_DIR/system/udev/99-elan-spi-fprintd.rules" /etc/udev/rules.d/99-elan-spi-fprintd.rules
install -Dm644 "$REPO_DIR/system/systemd/20-elan-spi-fprintd.conf" /etc/systemd/system/fprintd.service.d/20-elan-spi-fprintd.conf

cur_bufsiz=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || echo 0)
if (( cur_bufsiz < 32768 )); then
  if lsmod | grep -q '^spidev '; then
    modprobe -r spidev || true
  fi
  modprobe spidev
fi

udevadm control --reload-rules
udevadm trigger --subsystem-match=spi --attr-match=modalias="acpi:ELAN7001:" || true
udevadm trigger --subsystem-match=spi --attr-match=modalias="acpi:ELAN70A1:" || true
udevadm settle --timeout=5

systemctl daemon-reload
systemctl restart fprintd.service
systemctl --no-pager -l status fprintd.service
