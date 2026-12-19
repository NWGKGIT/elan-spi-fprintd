package transport

import (
	"testing"
	"unsafe"
)

func TestLinuxABI(t *testing.T) {
	// Linux struct spi_ioc_transfer is guaranteed to be 32 bytes.
	if got := unsafe.Sizeof(spiIOCTransfer{}); got != 32 {
		t.Fatalf("sizeof(spiIOCTransfer) = %d, want 32", got)
	}
	// SPI_IOC_MESSAGE(1) = _IOW('k', 0, 32) = 0x40206b00
	if got := spiIOCMessage(1); got != 0x40206b00 {
		t.Fatalf("SPI_IOC_MESSAGE(1) = 0x%x, want 0x40206b00", got)
	}
	// SPI_IOC_MESSAGE(2) = _IOW('k', 0, 64) = 0x40406b00
	if got := spiIOCMessage(2); got != 0x40406b00 {
		t.Fatalf("SPI_IOC_MESSAGE(2) = 0x%x, want 0x40406b00", got)
	}
	// HIDIOCSFEATURE(5) = _IOWR('H', 0x06, 5) = 0xc0054806
	if got := hidIOCSFeature(5); got != 0xc0054806 {
		t.Fatalf("HIDIOCSFEATURE(5) = 0x%x, want 0xc0054806", got)
	}
}
