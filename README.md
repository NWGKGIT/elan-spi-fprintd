# elan-spi-fprintd

Pure-Go, zero-CGo userspace driver and drop-in `net.reactivated.Fprint` (`fprintd`) D-Bus daemon for **ELAN SPI embedded fingerprint sensors** (`ELAN7001` / `ELAN70A1`, including `eFSA80SC` with touchpad PID `04f3:3104` on ASUS VivoBook laptops).

## Features

- **Zero CGo / Zero OpenCV dependency** — compiles to a single static Go binary.
- **Hardware-safe discovery** — dynamically resolves `ELAN7001`/`ELAN70A1` on sysfs (never hardcodes `/dev/spidev0.0`, explicitly refuses `spi-nor` flash devices) and verifies the HID Feature Report `0x0E` descriptor before issuing a sensor reset.
- **Native ELAN SPI protocol** — full support for `eFSA80SC` (`0x0e`, 80×80 HV) and legacy ELAN SPI sensors: volatile register calibration, GDAC binary search, background subtraction, finger debounce, 16-bit percentile normalization, rotation, movement estimation & frame stitching, and separable Gaussian smoothing.
- **Pure-Go SIFT + SIGFM matcher** — Lowe SIFT keypoint/descriptor extraction with pairwise geometric consistency matching (SIGFM), specifically solving the NBIS/bozorth3 non-discrimination problem on narrow swipe strips.
- **Drop-in `fprintd` D-Bus service** — implements `net.reactivated.Fprint.Manager` and `net.reactivated.Fprint.Device`, so standard `pam_fprintd.so`, `fprintd-list`, `fprintd-enroll`, `fprintd-verify`, `sudo`, `polkit`, and Omarchy's lock screen work natively without custom PAM modules.
- **Diagnostic & security tooling** — safe read-only `probe`, raw/stitched `.pgm` `capture`, and offline genuine-vs-impostor `benchmark` commands so you can verify match separation on your own hardware before enabling PAM.

## Architecture

```
cmd/elan-spi-fprintd/     CLI (probe, capture, benchmark, enroll, verify, list, delete, daemon)
internal/hw/              Safe sysfs SPI/HID discovery & HID report descriptor validation
internal/transport/       Linux spidev & hidraw ioctl layer (with mockable interfaces)
internal/elanspi/         ELAN SPI protocol, calibration, frame capture, stitching & smoothing
internal/sigfm/           Pure-Go Lowe SIFT extractor + SIGFM geometric matcher
internal/store/           Binary template storage under /var/lib/elan-spi-fprintd
internal/fprintd/         net.reactivated.Fprint D-Bus service (Manager + Device)
system/                   modprobe, udev, D-Bus policy, systemd service & resume hook
```

## Credits & License

Protocol register tables and frame stitching math are derived from:
- [mincrmatt12/elan-spi-fingerprint](https://github.com/mincrmatt12/elan-spi-fingerprint) and the `libfprint` `elanspi` driver
- [r4nd3l/elan-3104-fingerprint-linux](https://github.com/r4nd3l/elan-3104-fingerprint-linux) (`04f3:3104` capture fixes & SIGFM analysis)
- [goodix-fp-linux-dev/sigfm](https://github.com/goodix-fp-linux-dev/sigfm) (SIGFM geometric matching algorithm)

Licensed under **LGPL-2.1-or-later**. See [LICENSE](LICENSE).
