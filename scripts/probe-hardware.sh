#!/bin/bash
# Safely binds ELAN7001/ELAN70A1 to spidev (bufsiz=32768) and runs a read-only
# hardware probe to confirm sensor IC identification.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

install -Dm644 "$REPO_DIR/system/modprobe/elan-spidev.conf" /etc/modprobe.d/elan-spidev.conf
install -Dm644 "$REPO_DIR/system/udev/99-elan-spi-fprintd.rules" /etc/udev/rules.d/99-elan-spi-fprintd.rules

# Ensure spidev is loaded with bufsiz >= 32768.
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

echo "=== spidev bufsiz ==="
cat /sys/module/spidev/parameters/bufsiz

echo "=== Live hardware probe (without reset first) ==="
"$REPO_DIR/bin/elan-spi-fprintd" probe --reset=false || true

echo "=== Live hardware probe (with HID 0x0E + SW 0x31 reset) ==="
"$REPO_DIR/bin/elan-spi-fprintd" probe --reset=true
