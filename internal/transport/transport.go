package transport

import (
	"fmt"
	"os"
	"runtime"
	"unsafe"

	"golang.org/x/sys/unix"
)

// SPITransport abstracts half-duplex write-then-read SPI transactions so the
// ELAN protocol state machine can be tested cleanly without hardware.
type SPITransport interface {
	Transfer(write []byte, readLen int) ([]byte, error)
	Close() error
}

// HIDResetter triggers the hardware reset pulse on the companion ELAN touchpad.
type HIDResetter interface {
	Reset() error
	Close() error
}

// Linux ioctl encoding (asm-generic/ioctl.h).
const (
	iocWrite = 1
	iocRead  = 2

	spiIOCMagic = 'k'
	hidIOCMagic = 'H'
)

func ioc(dir, typ, nr, size uintptr) uintptr {
	return (dir << 30) | (size << 16) | (typ << 8) | nr
}

// spiIOCTransfer matches Linux `struct spi_ioc_transfer` (32 bytes on all 64-bit arches).
type spiIOCTransfer struct {
	TxBuf          uint64
	RxBuf          uint64
	Len            uint32
	SpeedHz        uint32
	DelayUsecs     uint16
	BitsPerWord    uint8
	CSChange       uint8
	TxNBits        uint8
	RxNBits        uint8
	WordDelayUsecs uint8
	Pad            uint8
}

func spiIOCMessage(n int) uintptr {
	size := uintptr(n) * unsafe.Sizeof(spiIOCTransfer{})
	return ioc(iocWrite, spiIOCMagic, 0, size)
}

func hidIOCSFeature(length int) uintptr {
	return ioc(iocWrite|iocRead, hidIOCMagic, 0x06, uintptr(length))
}

// LinuxSPI talks to a Linux /dev/spidevX.Y node using SPI_IOC_MESSAGE ioctls.
type LinuxSPI struct {
	f      *os.File
	bufsiz int
}

// OpenSPI opens a verified /dev/spidevX.Y node.
func OpenSPI(devPath string, bufsiz int) (*LinuxSPI, error) {
	if bufsiz <= 0 {
		bufsiz = 4096
	}
	f, err := os.OpenFile(devPath, os.O_RDWR, 0)
	if err != nil {
		return nil, fmt.Errorf("opening SPI device %s: %w", devPath, err)
	}
	return &LinuxSPI{f: f, bufsiz: bufsiz}, nil
}

// Transfer performs an atomic write-then-read SPI transaction under a single
// chip-select assertion (matching libfprint's FpiSpiTransfer).
func (s *LinuxSPI) Transfer(write []byte, readLen int) ([]byte, error) {
	if len(write) == 0 && readLen <= 0 {
		return nil, fmt.Errorf("SPI transfer requires write data or read length")
	}

	total := len(write) + max(readLen, 0)
	if total > s.bufsiz {
		return nil, fmt.Errorf("SPI transfer of %d bytes exceeds spidev bufsiz %d", total, s.bufsiz)
	}

	var xfers [2]spiIOCTransfer
	count := 0

	if len(write) > 0 {
		xfers[count] = spiIOCTransfer{
			TxBuf: uint64(uintptr(unsafe.Pointer(&write[0]))),
			Len:   uint32(len(write)),
		}
		count++
	}

	var readBuf []byte
	if readLen > 0 {
		readBuf = make([]byte, readLen)
		xfers[count] = spiIOCTransfer{
			RxBuf: uint64(uintptr(unsafe.Pointer(&readBuf[0]))),
			Len:   uint32(readLen),
		}
		count++
	}

	_, _, errno := unix.Syscall(
		unix.SYS_IOCTL,
		s.f.Fd(),
		spiIOCMessage(count),
		uintptr(unsafe.Pointer(&xfers[0])),
	)
	runtime.KeepAlive(write)
	runtime.KeepAlive(readBuf)
	runtime.KeepAlive(&xfers)

	if errno != 0 {
		return nil, fmt.Errorf("SPI_IOC_MESSAGE(%d) failed (wr=%d rd=%d): %w", count, len(write), readLen, errno)
	}

	return readBuf, nil
}

func (s *LinuxSPI) Close() error {
	if s.f == nil {
		return nil
	}
	err := s.f.Close()
	s.f = nil
	return err
}

// LinuxHID issues the ELAN hardware reset Feature Report (0x0E) via hidraw.
type LinuxHID struct {
	devPath string
}

// NewLinuxHID prepares a HID resetter for a verified hidraw path.
// The device is opened only for the duration of the reset ioctl (matching elanspi.c).
func NewLinuxHID(devPath string) *LinuxHID {
	return &LinuxHID{devPath: devPath}
}

// Reset sends Feature Report 0x0E ({0x0e, 0, 0, 0, 0}) via HIDIOCSFEATURE(5).
func (h *LinuxHID) Reset() error {
	f, err := os.OpenFile(h.devPath, os.O_RDWR, 0)
	if err != nil {
		return fmt.Errorf("opening HID device %s: %w", h.devPath, err)
	}
	defer f.Close()

	buf := [5]byte{0x0e, 0x00, 0x00, 0x00, 0x00}
	n, _, errno := unix.Syscall(
		unix.SYS_IOCTL,
		f.Fd(),
		hidIOCSFeature(len(buf)),
		uintptr(unsafe.Pointer(&buf[0])),
	)
	runtime.KeepAlive(&buf)

	if errno != 0 {
		return fmt.Errorf("HIDIOCSFEATURE(5) on %s failed: %w", h.devPath, errno)
	}
	if int(n) != len(buf) {
		return fmt.Errorf("HIDIOCSFEATURE(5) on %s returned %d bytes (expected %d)", h.devPath, n, len(buf))
	}
	return nil
}

func (h *LinuxHID) Close() error { return nil }
