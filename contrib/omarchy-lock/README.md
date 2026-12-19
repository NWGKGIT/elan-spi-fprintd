# Omarchy Lock Screen Fingerprint Visual Enhancement

Adds live visual feedback to Omarchy's Quickshell lock screen when using `elan-spi-fprintd` (or any `fprintd` press/swipe reader):

- **Scanning halo pulse** when `finger-present` flips to `true` on `/net/reactivated/Fprint/Device/0` (monitored via `dbus-monitor` only while the screen is locked — zero processes while unlocked).
- **Icon micro-shake & auto-fading plain-text hint** (`Center finger on sensor`, `Try again`, `Fingerprint not recognized`) on `VerifyStatus` / PAM retry messages without clearing a password being typed.
- Respects `Style.reduceMotion`, `Style.duration(...)`, Omarchy theme lock colors, and `Commons.Translations`.

## Applying on Omarchy

```bash
omarchy plugin clone omarchy.lock
cd ~/.config/omarchy/plugins/"$USER.lock"
patch -p0 < /path/to/elan-spi-fprintd/contrib/omarchy-lock/LockView.qml.patch
patch -p0 < /path/to/elan-spi-fprintd/contrib/omarchy-lock/Service.qml.patch
mkdir -p i18n
cp /path/to/elan-spi-fprintd/contrib/omarchy-lock/i18n/en.json i18n/
omarchy plugin validate ~/.config/omarchy/plugins/"$USER.lock"
omarchy restart shell
```

## Previewing States Without Locking

```bash
omarchy-shell lock previewFingerprint scanning ""
omarchy-shell lock previewFingerprint retry fingerprint.center
omarchy-shell lock previewFingerprint failed fingerprint.notRecognized
omarchy-shell lock hidePreview
```
