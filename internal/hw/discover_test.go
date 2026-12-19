package hw

import (
	"os"
	"path/filepath"
	"testing"
)

// Exact report descriptor captured from an ASUS Vivobook X1402ZA touchpad (04F3:3104).
var realElan3104Descriptor = []byte{
	0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
	0x29, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02, 0x95, 0x06, 0x81, 0x03,
	0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x03,
	0x81, 0x06, 0x05, 0x0c, 0x0a, 0x38, 0x02, 0x95, 0x01, 0x81, 0x06, 0x75, 0x08, 0x95, 0x03, 0x81,
	0x03, 0xc0, 0x06, 0x00, 0xff, 0x09, 0x01, 0x85, 0x0e, 0x09, 0xc5, 0x15, 0x00, 0x26, 0xff, 0x00,
	0x75, 0x08, 0x95, 0x04, 0xb1, 0x02, 0xc0,
}

func TestHasFeatureReport(t *testing.T) {
	if !HasFeatureReport(realElan3104Descriptor, 0x0e, 4) {
		t.Fatal("expected Feature Report 0x0E (4 bytes) to be detected in real 04F3:3104 descriptor")
	}
	if HasFeatureReport(realElan3104Descriptor, 0x0e, 8) {
		t.Fatal("should not match wrong byte length")
	}
	if HasFeatureReport(realElan3104Descriptor, 0x0f, 4) {
		t.Fatal("should not match non-existent report ID")
	}
	if HasFeatureReport(nil, 0x0e, 4) {
		t.Fatal("empty descriptor should return false")
	}
}

func TestDiscoverSkipsSpiNorAndFindsElan(t *testing.T) {
	root := t.TempDir()
	sysfs := filepath.Join(root, "sys")
	devfs := filepath.Join(root, "dev")

	// Create spi0.0 as motherboard spi-nor (must NEVER be selected)
	spiNorDir := filepath.Join(sysfs, "bus", "spi", "devices", "spi0.0")
	mustMkdir(t, spiNorDir)
	mustWrite(t, filepath.Join(spiNorDir, "uevent"), "DRIVER=spi-nor\nMODALIAS=spi:spi-nor\n")

	// Create spi-ELAN7001:00 bound to spidev1.0
	elanDir := filepath.Join(sysfs, "bus", "spi", "devices", "spi-ELAN7001:00")
	mustMkdir(t, filepath.Join(elanDir, "spidev", "spidev1.0"))
	mustWrite(t, filepath.Join(elanDir, "uevent"), "DRIVER=spidev\nMODALIAS=acpi:ELAN7001:\n")

	// spidev bufsiz = 32768
	bufsizDir := filepath.Join(sysfs, "module", "spidev", "parameters")
	mustMkdir(t, bufsizDir)
	mustWrite(t, filepath.Join(bufsizDir, "bufsiz"), "32768\n")

	// Unrelated mouse hidraw0
	hid0 := filepath.Join(sysfs, "class", "hidraw", "hidraw0", "device")
	mustMkdir(t, hid0)
	mustWrite(t, filepath.Join(hid0, "uevent"), "HID_ID=0003:0000248A:00008514\nHID_NAME=Wireless Receiver\n")

	// Matching ELAN touchpad hidraw2 (04F3:3104)
	hid2 := filepath.Join(sysfs, "class", "hidraw", "hidraw2", "device")
	mustMkdir(t, hid2)
	mustWrite(t, filepath.Join(hid2, "uevent"), "HID_ID=0018:000004F3:00003104\nHID_NAME=ASUE1300:00 04F3:3104\n")
	if err := os.WriteFile(filepath.Join(hid2, "report_descriptor"), realElan3104Descriptor, 0644); err != nil {
		t.Fatal(err)
	}

	info, err := DiscoverAt(sysfs, devfs)
	if err != nil {
		t.Fatalf("DiscoverAt failed: %v", err)
	}

	if info.ACPIID != "ELAN7001" {
		t.Fatalf("ACPIID = %q, want ELAN7001", info.ACPIID)
	}
	if info.SPIDevPath != filepath.Join(devfs, "spidev1.0") {
		t.Fatalf("SPIDevPath = %q, want %s", info.SPIDevPath, filepath.Join(devfs, "spidev1.0"))
	}
	if info.HIDDevPath != filepath.Join(devfs, "hidraw2") {
		t.Fatalf("HIDDevPath = %q, want %s", info.HIDDevPath, filepath.Join(devfs, "hidraw2"))
	}
	if info.Rotation != Rotation90Right || !info.Rotation.HVFlipped() {
		t.Fatalf("Rotation = %v, want 90right (HVFlipped)", info.Rotation)
	}
	if err := info.ReadyForIO(); err != nil {
		t.Fatalf("ReadyForIO unexpectedly failed: %v", err)
	}
}

func TestReadyForIOBlocksSmallBufsiz(t *testing.T) {
	info := &DeviceInfo{
		ACPIID:            "ELAN7001",
		SPIDeviceName:     "spi-ELAN7001:00",
		SPIDriver:         "spidev",
		SPIDevPath:        "/dev/spidev1.0",
		SpidevBufsiz:      4096,
		HIDDevPath:        "/dev/hidraw2",
		HIDVID:            0x04f3,
		HIDPID:            0x3104,
		HIDResetSupported: true,
	}
	if err := info.ReadyForIO(); err == nil {
		t.Fatal("expected ReadyForIO to fail when bufsiz=4096")
	}
}

func TestDiscoverRefusesSpiNorOnly(t *testing.T) {
	root := t.TempDir()
	sysfs := filepath.Join(root, "sys")
	devfs := filepath.Join(root, "dev")

	spiNorDir := filepath.Join(sysfs, "bus", "spi", "devices", "spi0.0")
	mustMkdir(t, spiNorDir)
	mustWrite(t, filepath.Join(spiNorDir, "uevent"), "DRIVER=spi-nor\nMODALIAS=spi:spi-nor\n")
	mustMkdir(t, filepath.Join(sysfs, "class", "hidraw"))

	if _, err := DiscoverAt(sysfs, devfs); err == nil {
		t.Fatal("expected error when only spi-nor is present")
	}
}

func mustMkdir(t *testing.T, path string) {
	t.Helper()
	if err := os.MkdirAll(path, 0755); err != nil {
		t.Fatal(err)
	}
}

func mustWrite(t *testing.T, path, content string) {
	t.Helper()
	if err := os.WriteFile(path, []byte(content), 0644); err != nil {
		t.Fatal(err)
	}
}
