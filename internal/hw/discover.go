package hw

import (
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
)

const (
	ElanTouchpadVID = 0x04f3
	MinSpidevBufsiz = 32768
	ResetReportID   = 0x0e
	ResetReportData = 4 // 4 data bytes + 1 report ID byte = 5 bytes total
)

// Rotation describes how raw sensor coordinates map to user swipe orientation.
type Rotation uint8

const (
	RotationNone    Rotation = 0
	Rotation90Left  Rotation = 1
	Rotation180     Rotation = 2
	Rotation90Right Rotation = 3
)

func (r Rotation) String() string {
	switch r {
	case RotationNone:
		return "none"
	case Rotation90Left:
		return "90left"
	case Rotation180:
		return "180"
	case Rotation90Right:
		return "90right"
	default:
		return fmt.Sprintf("unknown(%d)", uint8(r))
	}
}

// HVFlipped returns true when sensor width and height swap after rotation.
func (r Rotation) HVFlipped() bool {
	return (r & 1) == 1
}

// SupportedDevice maps an ACPI SPI modalias + companion ELAN touchpad HID PID
// to its frame rotation quirk.
type SupportedDevice struct {
	ACPIID   string
	HIDVID   uint16
	HIDPID   uint16
	Rotation Rotation
}

// SupportedDevices is the verified device table (elanspi.h + PID 04f3:3104).
var SupportedDevices = []SupportedDevice{
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x3104, Rotation: Rotation90Right},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x3057, Rotation: Rotation180},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x3087, Rotation: Rotation180},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x30c6, Rotation: Rotation180},
	{ACPIID: "ELAN70A1", HIDVID: ElanTouchpadVID, HIDPID: 0x3134, Rotation: Rotation90Left},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x3148, Rotation: Rotation180},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x30b2, Rotation: RotationNone},
	{ACPIID: "ELAN70A1", HIDVID: ElanTouchpadVID, HIDPID: 0x30b2, Rotation: RotationNone},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x309f, Rotation: Rotation180},
	{ACPIID: "ELAN7001", HIDVID: ElanTouchpadVID, HIDPID: 0x241f, Rotation: RotationNone},
}

// DeviceInfo describes a discovered ELAN SPI fingerprint sensor and companion HID node.
type DeviceInfo struct {
	ACPIID            string
	SPISysfsPath      string
	SPIDeviceName     string // e.g. "spi-ELAN7001:00"
	SPIDriver         string // e.g. "spidev" or "" if unbound
	SPIDevPath        string // e.g. "/dev/spidev1.0" or "" if unbound
	SpidevBufsiz      int    // 0 if spidev module is not loaded
	HIDDevPath        string // e.g. "/dev/hidraw2"
	HIDName           string
	HIDVID            uint16
	HIDPID            uint16
	HIDResetSupported bool
	Rotation          Rotation
}

// ReadyForIO returns an actionable error if the hardware was discovered but
// cannot yet be opened safely (e.g., spidev not bound, bufsiz too small, or
// HID reset feature report missing).
func (d *DeviceInfo) ReadyForIO() error {
	if d.SPIDriver != "spidev" || d.SPIDevPath == "" {
		return fmt.Errorf("SPI device %s (%s) is not bound to spidev (driver=%q); install udev rule and modprobe spidev", d.SPIDeviceName, d.ACPIID, d.SPIDriver)
	}
	if d.SpidevBufsiz < MinSpidevBufsiz {
		return fmt.Errorf("spidev bufsiz is %d bytes (need >= %d); set 'options spidev bufsiz=%d' in /etc/modprobe.d/elan-spidev.conf and reload spidev", d.SpidevBufsiz, MinSpidevBufsiz, MinSpidevBufsiz)
	}
	if d.HIDDevPath == "" {
		return fmt.Errorf("companion ELAN touchpad HID device (%04x:%04x) not found", d.HIDVID, d.HIDPID)
	}
	if !d.HIDResetSupported {
		return fmt.Errorf("HID device %s (%04x:%04x) does not advertise Feature Report 0x%02x (%d bytes); refusing to send reset", d.HIDDevPath, d.HIDVID, d.HIDPID, ResetReportID, ResetReportData)
	}
	return nil
}

// Discover finds an ELAN SPI fingerprint sensor using the live /sys and /dev trees.
func Discover() (*DeviceInfo, error) {
	return DiscoverAt("/sys", "/dev")
}

// DiscoverAt locates a supported ELAN SPI fingerprint sensor under sysfsRoot and devRoot.
// It explicitly ignores non-ELAN SPI devices such as spi-nor motherboard flash.
func DiscoverAt(sysfsRoot, devRoot string) (*DeviceInfo, error) {
	spiMatch, err := findElanSPI(sysfsRoot, devRoot)
	if err != nil {
		return nil, err
	}

	hidMatches, err := findElanHIDs(sysfsRoot, devRoot)
	if err != nil {
		return nil, err
	}

	var matchedEntry *SupportedDevice
	var matchedHID *hidCandidate
	for i := range hidMatches {
		cand := &hidMatches[i]
		for j := range SupportedDevices {
			entry := &SupportedDevices[j]
			if entry.ACPIID == spiMatch.acpiID && entry.HIDVID == cand.vid && entry.HIDPID == cand.pid {
				matchedEntry = entry
				matchedHID = cand
				break
			}
		}
		if matchedEntry != nil {
			break
		}
	}

	if matchedEntry == nil {
		if len(hidMatches) > 0 {
			return nil, fmt.Errorf("found SPI sensor %s (%s) and ELAN HID %04x:%04x, but this combination is not in the supported table",
				spiMatch.devName, spiMatch.acpiID, hidMatches[0].vid, hidMatches[0].pid)
		}
		return nil, fmt.Errorf("found SPI sensor %s (%s) but no matching ELAN touchpad hidraw device", spiMatch.devName, spiMatch.acpiID)
	}

	bufsiz := readSpidevBufsiz(sysfsRoot)

	return &DeviceInfo{
		ACPIID:            spiMatch.acpiID,
		SPISysfsPath:      spiMatch.sysfsPath,
		SPIDeviceName:     spiMatch.devName,
		SPIDriver:         spiMatch.driver,
		SPIDevPath:        spiMatch.devPath,
		SpidevBufsiz:      bufsiz,
		HIDDevPath:        matchedHID.devPath,
		HIDName:           matchedHID.name,
		HIDVID:            matchedHID.vid,
		HIDPID:            matchedHID.pid,
		HIDResetSupported: matchedHID.resetSupported,
		Rotation:          matchedEntry.Rotation,
	}, nil
}

type spiCandidate struct {
	acpiID    string
	sysfsPath string
	devName   string
	driver    string
	devPath   string
}

func findElanSPI(sysfsRoot, devRoot string) (*spiCandidate, error) {
	spiDir := filepath.Join(sysfsRoot, "bus", "spi", "devices")
	entries, err := os.ReadDir(spiDir)
	if err != nil {
		return nil, fmt.Errorf("reading %s: %w", spiDir, err)
	}

	for _, e := range entries {
		devPath := filepath.Join(spiDir, e.Name())
		uevent := parseUevent(filepath.Join(devPath, "uevent"))
		modalias := uevent["MODALIAS"]
		if modalias == "" {
			if raw, rerr := os.ReadFile(filepath.Join(devPath, "modalias")); rerr == nil {
				modalias = strings.TrimSpace(string(raw))
			}
		}

		// Hard safety guard: never touch SPI-NOR flash or non-ELAN SPI devices.
		driver := uevent["DRIVER"]
		if driver == "spi-nor" || strings.Contains(modalias, "spi-nor") {
			continue
		}

		acpiID := extractElanACPIID(modalias)
		if acpiID == "" {
			continue
		}

		// Resolve driver symlink if uevent didn't include DRIVER.
		if driver == "" {
			if target, lerr := os.Readlink(filepath.Join(devPath, "driver")); lerr == nil {
				driver = filepath.Base(target)
			}
		}

		var spidevNode string
		if driver == "spidev" {
			spidevDir := filepath.Join(devPath, "spidev")
			if spidevEntries, serr := os.ReadDir(spidevDir); serr == nil {
				for _, se := range spidevEntries {
					if strings.HasPrefix(se.Name(), "spidev") {
						spidevNode = filepath.Join(devRoot, se.Name())
						break
					}
				}
			}
		}

		return &spiCandidate{
			acpiID:    acpiID,
			sysfsPath: devPath,
			devName:   e.Name(),
			driver:    driver,
			devPath:   spidevNode,
		}, nil
	}

	return nil, errors.New("no ELAN7001/ELAN70A1 SPI fingerprint device found in sysfs")
}

func extractElanACPIID(modalias string) string {
	// Expected format: "acpi:ELAN7001:" or "acpi:ELAN70A1:"
	if !strings.HasPrefix(modalias, "acpi:") {
		return ""
	}
	id := strings.TrimPrefix(modalias, "acpi:")
	id = strings.TrimSuffix(id, ":")
	switch id {
	case "ELAN7001", "ELAN70A1":
		return id
	default:
		return ""
	}
}

type hidCandidate struct {
	devPath        string
	name           string
	vid            uint16
	pid            uint16
	resetSupported bool
}

func findElanHIDs(sysfsRoot, devRoot string) ([]hidCandidate, error) {
	hidDir := filepath.Join(sysfsRoot, "class", "hidraw")
	entries, err := os.ReadDir(hidDir)
	if err != nil {
		return nil, fmt.Errorf("reading %s: %w", hidDir, err)
	}

	var out []hidCandidate
	for _, e := range entries {
		if !strings.HasPrefix(e.Name(), "hidraw") {
			continue
		}
		devDir := filepath.Join(hidDir, e.Name(), "device")
		uevent := parseUevent(filepath.Join(devDir, "uevent"))
		vid, pid, ok := parseHIDID(uevent["HID_ID"])
		if !ok || vid != ElanTouchpadVID {
			continue
		}

		desc, _ := os.ReadFile(filepath.Join(devDir, "report_descriptor"))
		out = append(out, hidCandidate{
			devPath:        filepath.Join(devRoot, e.Name()),
			name:           uevent["HID_NAME"],
			vid:            vid,
			pid:            pid,
			resetSupported: HasFeatureReport(desc, ResetReportID, ResetReportData),
		})
	}
	return out, nil
}

func parseHIDID(val string) (vid, pid uint16, ok bool) {
	// Format: BBBB:VVVVVVVV:PPPPPPPP (hex)
	parts := strings.Split(strings.TrimSpace(val), ":")
	if len(parts) != 3 {
		return 0, 0, false
	}
	v, err1 := strconv.ParseUint(parts[1], 16, 32)
	p, err2 := strconv.ParseUint(parts[2], 16, 32)
	if err1 != nil || err2 != nil {
		return 0, 0, false
	}
	return uint16(v), uint16(p), true
}

func parseUevent(path string) map[string]string {
	res := make(map[string]string)
	raw, err := os.ReadFile(path)
	if err != nil {
		return res
	}
	for _, line := range strings.Split(string(raw), "\n") {
		k, v, found := strings.Cut(strings.TrimSpace(line), "=")
		if found && k != "" {
			res[k] = v
		}
	}
	return res
}

func readSpidevBufsiz(sysfsRoot string) int {
	raw, err := os.ReadFile(filepath.Join(sysfsRoot, "module", "spidev", "parameters", "bufsiz"))
	if err != nil {
		return 0
	}
	n, err := strconv.Atoi(strings.TrimSpace(string(raw)))
	if err != nil {
		return 0
	}
	return n
}

// HasFeatureReport parses a USB/I2C HID report descriptor and returns true if
// a Feature item with the given reportID and exact byte payload length exists.
func HasFeatureReport(desc []byte, reportID uint8, dataBytes int) bool {
	var curReportID uint8
	var reportSize uint32
	var reportCount uint32

	i := 0
	for i < len(desc) {
		b := desc[i]
		i++

		// Long item (0xfe): [0xfe, dataSize, longItemTag, data...]
		if b == 0xfe {
			if i+2 > len(desc) {
				break
			}
			dlen := int(desc[i])
			i += 2 + dlen
			continue
		}

		sizeCode := b & 0x03
		dlen := int(sizeCode)
		if sizeCode == 3 {
			dlen = 4
		}
		if i+dlen > len(desc) {
			break
		}

		var val uint32
		for k := 0; k < dlen; k++ {
			val |= uint32(desc[i+k]) << (8 * k)
		}
		i += dlen

		itemType := (b >> 2) & 0x03
		itemTag := (b >> 4) & 0x0f

		switch itemType {
		case 1: // Global
			switch itemTag {
			case 0x7: // Report Size (bits)
				reportSize = val
			case 0x8: // Report ID
				curReportID = uint8(val)
			case 0x9: // Report Count
				reportCount = val
			}
		case 0: // Main
			if itemTag == 0xb { // Feature
				totalBits := reportSize * reportCount
				if curReportID == reportID && totalBits == uint32(dataBytes*8) {
					return true
				}
			}
		}
	}
	return false
}
