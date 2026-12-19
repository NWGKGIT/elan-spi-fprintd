# elan-spi-fprintd

Pure-Go, zero-CGo userspace driver and drop-in `net.reactivated.Fprint` (`fprintd`) D-Bus daemon for **ELAN SPI embedded fingerprint sensors** (`ELAN7001` / `ELAN70A1`, including `eFSA80SC` with touchpad PID `04f3:3104` on ASUS VivoBook laptops).

Unlike legacy `libfprint` approaches that force `eFSA80SC` into slow swipe stitching with a patched C fork and OpenCV (~400 MB), `elan-spi-fprintd` drives the full **`80×80` capacitive area array natively in tap/press mode** (`scan-type: "press"`) inside a single ~10 MB static Go binary—giving you Windows-Hello-style tap-to-unlock with zero CGo and zero OpenCV dependencies.

## Features

- **Pure Go / Zero CGo / Zero OpenCV** — single static binary (~10 MB RSS under strict systemd sandboxing).
- **Hardware-safe discovery** — dynamically resolves `ELAN7001`/`ELAN70A1` on sysfs (never hardcodes `/dev/spidev0.0`, explicitly refuses `spi-nor` motherboard flash) and parses the companion HID report descriptor to verify Feature Report `0x0E` before issuing hardware reset.
- **Native full-area `80×80` press mode** — 4-quadrant flat-contact coverage gate, multi-frame temporal averaging, and O(W×H) summed-area local contrast normalization (`r=8`). Swipe mode (`CaptureSwipe` + `fpi-assembling`) is also included for narrow strip ELAN SPI sensors.
- **Pure-Go Lowe SIFT + Sub-Pixel SIGFM + 2D Rigid Consensus** — extracts 128-dim SIFT descriptors with sub-pixel coordinates, requires spatially distinct 2D rigid-transform inliers (`>= 6`), and scores pairwise geometric consistency symmetrically.
- **Drop-in `fprintd` D-Bus service** — implements `net.reactivated.Fprint.Manager` and `net.reactivated.Fprint.Device` via a systemd drop-in for `fprintd.service`, so stock `pam_fprintd.so`, `fprintd-list`, `fprintd-enroll`, `fprintd-verify`, `sudo`, `polkit`, and Omarchy's lock screen work unmodified.
- **Live Omarchy lock screen visual** (`contrib/omarchy-lock/`) — enhances Omarchy's Quickshell lock screen with a live D-Bus scanning halo ring pulse when a finger touches the sensor, subtle micro-shake on mismatch/re-center, and auto-fading plain-text hints.

## Measured Hardware Results

Tested on **ASUS VivoBook X1402ZA** (`ELAN7001` on `/dev/spidev1.0`, `eFSA80SC` 80×80, companion HID `04f3:3104`, 15 enrolled taps, `threshold=150`, `minRigidInliers=6`):

| Check | Result | Rigid Inliers | Score Range |
|---|---|---|---|
| Genuine natural unlock taps (5 taps) | **5 / 5 accepted (100%)** | `14 – 33` | `2,704 – 116,503` |
| Impostor different finger (5 taps × 15 templates) | **0 / 5 accepted (0%)** | `2 – 4` | `0` (max raw SIGFM `8`) |

## Quick Start (Arch / Omarchy)

### 1. Build & Test

```bash
make test
make build
```

### 2. Install `fprintd` (for `pam_fprintd.so` and CLI tools) and `elan-spi-fprintd`

```bash
sudo pacman -S --needed fprintd
sudo ./scripts/install-system.sh
```

This installs:
- `/usr/local/bin/elan-spi-fprintd`
- `/etc/modprobe.d/elan-spidev.conf` (`options spidev bufsiz=32768`)
- `/etc/udev/rules.d/99-elan-spi-fprintd.rules` (binds only `acpi:ELAN7001:` / `acpi:ELAN70A1:` to `spidev`)
- `/etc/systemd/system/fprintd.service.d/20-elan-spi-fprintd.conf` (runs `elan-spi-fprintd daemon` under `fprintd.service`'s strict sandbox)

### 3. Probe & Self-Test Before Enabling PAM

```bash
sudo elan-spi-fprintd probe --calibrate
sudo elan-spi-fprintd selftest
```

Verify that genuine taps match cleanly and impostor taps score `0` before enabling PAM.

### 4. Enroll & Enable PAM

```bash
sudo fprintd-enroll -f right-index-finger "$USER"
fprintd-verify
```

On **Omarchy**:
```bash
omarchy-apply-fingerprint-pam
omarchy-apply-lock
```

On other Linux distros, enable `pam_fprintd.so` as `sufficient` above `pam_unix.so` (always keep password fallback intact!).

## CLI Reference

```
elan-spi-fprintd probe [--reset] [--calibrate]
elan-spi-fprintd selftest [--enroll 15] [--verify 5] [--impostor 5] [--threshold 150]
elan-spi-fprintd capture -o <file.pgm> [-n 1]
elan-spi-fprintd benchmark --genuine <dir> --impostor <dir>
elan-spi-fprintd enroll [--user U] [--finger F] [--stages 15]
elan-spi-fprintd verify [--user U] [--finger any] [--threshold 150]
elan-spi-fprintd list [--user U]
elan-spi-fprintd delete [--user U] [--finger F | --all]
elan-spi-fprintd daemon [--threshold 150] [--stages 15]
```

## Architecture

```
cmd/elan-spi-fprintd/     CLI & daemon entrypoint
internal/hw/              Safe sysfs SPI/HID discovery & HID report descriptor parser
internal/transport/       Linux spidev & hidraw ioctl layer (zero CGo)
internal/elanspi/         ELAN SPI protocol, HV/legacy calibration, press & swipe capture
internal/sigfm/           Pure-Go Lowe SIFT + sub-pixel SIGFM + 2D rigid consensus matcher
internal/store/           Atomic root-only binary template store (/var/lib/elan-spi-fprintd)
internal/fprintd/         net.reactivated.Fprint D-Bus Manager & Device service
system/                   modprobe, udev, systemd drop-in, D-Bus policy
scripts/                  Hardware probe & system install helpers
contrib/omarchy-lock/     Enhanced Omarchy Quickshell lock screen visual files
```

## Credits & License

Protocol register tables and swipe frame assembly math are derived from:
- [mincrmatt12/elan-spi-fingerprint](https://github.com/mincrmatt12/elan-spi-fingerprint) and the `libfprint` `elanspi` driver
- [r4nd3l/elan-3104-fingerprint-linux](https://github.com/r4nd3l/elan-3104-fingerprint-linux) (`04f3:3104` investigation & SIGFM evaluation)
- [goodix-fp-linux-dev/sigfm](https://github.com/goodix-fp-linux-dev/sigfm) (SIGFM geometric matching algorithm)

Licensed under **LGPL-2.1-or-later**. See [LICENSE](LICENSE).
