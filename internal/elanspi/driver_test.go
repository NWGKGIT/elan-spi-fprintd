package elanspi

import (
	"context"
	"math"
	"path/filepath"
	"testing"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
)

// mockEFSA80SC simulates an ELAN7001 / eFSA80SC (80x80, id=0x0e) sensor over SPI.
type mockEFSA80SC struct {
	page        uint8
	protected   bool
	regs        [2][256]uint8
	gdac        uint16
	frames      [][]uint16
	frameIdx    int
	resetCount  int
	captureSent bool
}

func newMockEFSA80SC(frames [][]uint16) *mockEFSA80SC {
	return &mockEFSA80SC{
		protected: true,
		frames:    frames,
	}
}

func (m *mockEFSA80SC) Reset() error {
	m.resetCount++
	return nil
}

func (m *mockEFSA80SC) Close() error { return nil }

func (m *mockEFSA80SC) Transfer(write []byte, readLen int) ([]byte, error) {
	if len(write) == 0 {
		return nil, nil
	}
	cmd := write[0]
	switch {
	case cmd == 0x31: // sw reset
		m.protected = true
		m.page = 0
		return nil, nil
	case cmd == 0x04: // start calib
		return nil, nil
	case cmd == 0x01: // trigger capture
		m.captureSent = true
		return nil, nil
	case cmd == 0x07 && len(write) == 2: // select page
		m.page = write[1] & 1
		return nil, nil
	case cmd == 0x03: // read status
		st := uint8(0x00)
		if m.captureSent {
			st = 0x04 // ready
		}
		return []byte{st}, nil
	case cmd == 0x08: // height - 1 => 0x4f (+1 = 0x50 = 80)
		return []byte{0x4f}, nil
	case cmd == 0x09: // width - 1 => 0x4f (+1 = 0x50 = 80)
		return []byte{0x4f}, nil
	case cmd == 0x0a: // version => (0x20 & 0x70) >> 4 = 2 => eFSA80SC
		return []byte{0x20}, nil
	case cmd&0xc0 == 0x40: // read reg
		reg := cmd & 0x3f
		return []byte{m.regs[m.page][reg]}, nil
	case cmd&0xc0 == 0x80 && len(write) == 2: // write reg
		reg := cmd & 0x3f
		val := write[1]
		if m.page == 0 && reg == 0x00 {
			m.protected = (val != 0x5a)
		}
		if !m.protected || (m.page == 0 && reg == 0x00) {
			m.regs[m.page][reg] = val
		}
		if m.page == 0 && (reg == 0x06 || reg == 0x07) {
			m.gdac = (uint16(m.regs[0][0x06]) << 2) | uint16(m.regs[0][0x07]&3)
		}
		return nil, nil
	case cmd == 0x10: // read HV image (with 0xff padding)
		m.captureSent = false
		var px []uint16
		if m.protected && len(m.frames) > 0 {
			idx := m.frameIdx
			if idx >= len(m.frames) {
				idx = len(m.frames) - 1
			}
			px = m.frames[idx]
			m.frameIdx++
		} else {
			// During calibration, return uniform mean inversely proportional to GDAC
			// so binary search converges to target mean ~3000.
			px = make([]uint16, 80*80)
			val := uint16(6000 - int(m.gdac)*12)
			if int(m.gdac)*12 >= 6000 {
				val = 100
			}
			for i := range px {
				px[i] = val
			}
		}
		return encodeHVFrame(px, readLen), nil
	}
	return make([]byte, readLen), nil
}

func encodeHVFrame(px []uint16, totalLen int) []byte {
	out := make([]byte, totalLen)
	for i := range out {
		out[i] = 0xff
	}
	pos := 0
	for _, v := range px {
		hi := uint8(v >> 8)
		lo := uint8(v & 0xff)
		// Avoid 0xff in synthetic pixel bytes since 0xff is padding on the wire.
		if hi == 0xff {
			hi = 0xfe
		}
		if lo == 0xff {
			lo = 0xfe
		}
		out[pos] = hi
		out[pos+1] = lo
		pos += 2
		// Sprinkle 0xff padding every row like real hardware.
		if pos%160 == 0 && pos+4 < totalLen {
			pos += 4
		}
	}
	return out
}

func makeUniformFrame(val uint16) []uint16 {
	f := make([]uint16, 80*80)
	for i := range f {
		f[i] = val
	}
	return f
}

func makeRidgeFrame(bg uint16, shiftY float64) []uint16 {
	f := make([]uint16, 80*80)
	for y := 0; y < 80; y++ {
		for x := 0; x < 80; x++ {
			// Synthetic ridges with stddev > 1000 so guessImage classifies as fingerprint
			// and consecutive shifted frames exceed minFrameToFrameDiff.
			wave := math.Sin(2*math.Pi*(float64(x)+shiftY)/10.0) * 1400
			mod := math.Cos(2*math.Pi*(float64(y)*0.5+float64(x)*0.2)/16.0) * 600
			val := int(bg) + 2500 + int(wave+mod)
			if val < int(bg) {
				val = int(bg)
			}
			f[y*80+x] = uint16(val)
		}
	}
	return f
}

func TestDetermineSensorEFSA80SC(t *testing.T) {
	s, ok := determineSensor(0x50, 0x50, 0x00, 0x20)
	if !ok {
		t.Fatal("expected eFSA80SC to be recognized")
	}
	if s.ID != 0x0e || s.Name != "eFSA80SC" || s.Width != 80 || s.Height != 80 || s.IsOTP {
		t.Fatalf("unexpected sensor entry: %+v", s)
	}
}

func TestProbeInitAndCaptureSwipe(t *testing.T) {
	bgVal := uint16(3000)
	var frames [][]uint16
	// 1 background frame after calibration
	frames = append(frames, makeUniformFrame(bgVal))
	// 2 empty frames before finger arrives
	frames = append(frames, makeUniformFrame(bgVal-100), makeUniformFrame(bgVal-100))
	// 2 debounce frames for finger down
	frames = append(frames, makeRidgeFrame(bgVal, 0), makeRidgeFrame(bgVal, 4))
	// 10 shifted swipe frames
	for i := 0; i < 10; i++ {
		frames = append(frames, makeRidgeFrame(bgVal, float64(i)*5.0))
	}
	// 4 empty frames (2 to end swipe + 2 to debounce finger up)
	for i := 0; i < 4; i++ {
		frames = append(frames, makeUniformFrame(bgVal-100))
	}

	mock := newMockEFSA80SC(frames)
	drv := NewDriver(mock, mock, hw.Rotation90Right)
	drv.resetDelay = 0
	drv.frameDelay = 0
	drv.pollDelay = 0

	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	probe, err := drv.Probe(ctx, false)
	if err != nil {
		t.Fatalf("Probe failed: %v", err)
	}
	if !probe.Recognized || probe.Sensor.Name != "eFSA80SC" {
		t.Fatalf("unexpected probe result: %+v", probe)
	}
	if mock.resetCount != 0 {
		t.Fatalf("Probe(doReset=false) should not trigger HID reset, got %d", mock.resetCount)
	}

	if err := drv.Init(ctx); err != nil {
		t.Fatalf("Init failed: %v", err)
	}
	if mock.resetCount != 1 {
		t.Fatalf("expected 1 HID reset during Init, got %d", mock.resetCount)
	}
	if !mock.protected {
		t.Fatal("expected calibration registers to be re-protected after Init")
	}

	var events []CaptureEvent
	img, err := drv.CaptureSwipe(ctx, func(ev CaptureEvent) {
		events = append(events, ev)
	})
	if err != nil {
		t.Fatalf("CaptureSwipe failed: %v", err)
	}
	if len(events) != 2 || events[0] != EventFingerPresent || events[1] != EventFingerRemoved {
		t.Fatalf("unexpected capture events: %v", events)
	}
	if img.Width != 120 || img.Height < 43 {
		t.Fatalf("unexpected stitched dimensions: %dx%d", img.Width, img.Height)
	}

	// Verify PGM round-trip.
	pgmPath := filepath.Join(t.TempDir(), "swipe.pgm")
	if err := WritePGM(pgmPath, img); err != nil {
		t.Fatalf("WritePGM failed: %v", err)
	}
	loaded, err := ReadPGM(pgmPath)
	if err != nil {
		t.Fatalf("ReadPGM failed: %v", err)
	}
	if loaded.Width != img.Width || loaded.Height != img.Height || len(loaded.Data) != len(img.Data) {
		t.Fatalf("PGM round-trip mismatch")
	}
}

func TestCapturePressFullArea(t *testing.T) {
	bgVal := uint16(3000)
	var frames [][]uint16
	// 1 background frame after calibration
	frames = append(frames, makeUniformFrame(bgVal))
	// 2 empty frames
	frames = append(frames, makeUniformFrame(bgVal-50), makeUniformFrame(bgVal-50))
	// 2 debounce + 3 settled full-pad ridge frames
	for i := 0; i < 6; i++ {
		frames = append(frames, makeRidgeFrame(bgVal, 0))
	}
	// 3 empty frames for finger lift
	for i := 0; i < 3; i++ {
		frames = append(frames, makeUniformFrame(bgVal-50))
	}

	mock := newMockEFSA80SC(frames)
	drv := NewDriver(mock, mock, hw.Rotation90Right)
	drv.resetDelay = 0
	drv.frameDelay = 0
	drv.pollDelay = 0

	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()

	if err := drv.Init(ctx); err != nil {
		t.Fatalf("Init: %v", err)
	}
	var events []CaptureEvent
	img, err := drv.Capture(ctx, func(ev CaptureEvent) {
		events = append(events, ev)
	})
	if err != nil {
		t.Fatalf("Capture (press): %v", err)
	}
	if img.Width != 80 || img.Height != 80 {
		t.Fatalf("expected 80x80 press image, got %dx%d", img.Width, img.Height)
	}
	if len(events) != 2 || events[0] != EventFingerPresent || events[1] != EventFingerRemoved {
		t.Fatalf("unexpected events: %v", events)
	}
}

func TestInitRestoresBaselineWhenFingerOnSensor(t *testing.T) {
	bgVal := uint16(3000)
	// First driver calibrates on an empty pad and exports clean baseline.
	cleanMock := newMockEFSA80SC([][]uint16{makeUniformFrame(bgVal)})
	cleanDrv := NewDriver(cleanMock, cleanMock, hw.Rotation90Right)
	cleanDrv.resetDelay = 0
	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	if err := cleanDrv.Init(ctx); err != nil {
		t.Fatalf("clean Init: %v", err)
	}
	base := cleanDrv.ExportBaseline()
	if base == nil || base.BGStddev != 0 {
		t.Fatalf("expected clean baseline, got %+v", base)
	}

	// Second driver starts with a finger ALREADY touching the pad (high ridge stddev).
	fingerMock := newMockEFSA80SC([][]uint16{makeRidgeFrame(bgVal, 0)})
	fingerDrv := NewDriver(fingerMock, fingerMock, hw.Rotation90Right)
	fingerDrv.resetDelay = 0
	fingerDrv.SetBaseline(base)
	if err := fingerDrv.Init(ctx); err != nil {
		t.Fatalf("finger-on-pad Init: %v", err)
	}
	cal := fingerDrv.Calibration()
	if !cal.FromCache || cal.GDAC != base.GDAC || cal.BGMean != base.BGMean {
		t.Fatalf("expected cached baseline restore, got %+v (want gdac=0x%04x)", cal, base.GDAC)
	}
}
