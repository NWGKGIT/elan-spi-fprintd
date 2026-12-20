package elanspi

import (
	"context"
	"errors"
	"fmt"
	"math"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/transport"
)

var (
	ErrSwipeTooShort   = errors.New("swipe too short")
	ErrFingerOnSensor  = errors.New("finger on sensor during calibration")
	ErrCaptureTimeout  = errors.New("timed out waiting for sensor frame")
	ErrIncompleteFrame = errors.New("incomplete HV frame received")
)

const (
	maxFrameHeight      = 43
	minFramesDebounce   = 2
	swipeFramesDiscard  = 1
	minFramesSwipe      = 7 + swipeFramesDiscard
	maxFramesSwipe      = 20 + swipeFramesDiscard
	minFrameToFrameDiff = 250 * 250

	hvCalibrationTargetMean = 3000
	hvSensorFrameDelay      = 23 * time.Millisecond
	hvCaptureTimeout        = 150 * time.Millisecond
	oldCaptureTimeout       = 250 * time.Millisecond
	waitPollDelay           = 15 * time.Millisecond

	maxOldStage1CalibMean = 1000
	minOldStage2CalibMean = 3000
	maxOldStage2CalibMean = 8000
)

// CaptureEvent reports live finger presence during CaptureSwipe.
type CaptureEvent int

const (
	EventFingerPresent CaptureEvent = iota
	EventFingerRemoved
)

// ProbeResult holds the sensor identification read from hardware.
type ProbeResult struct {
	InitialStatus uint8
	RawHeight     uint8
	RawWidth      uint8
	Reg17         uint8
	RawVersion    uint8
	Sensor        SensorEntry
	Recognized    bool
}

// CalibInfo records diagnostics from the most recent sensor calibration.
type CalibInfo struct {
	GDAC       uint16
	BGMean     int
	BGStddev   int
	SensorName string
	FromCache  bool
}

// CalibBaseline stores a verified empty-pad calibration snapshot so subsequent
// Init calls cannot be poisoned if a finger is already touching the sensor.
type CalibBaseline struct {
	SensorID uint8
	GDAC     uint16
	BGImage  []uint16
	BGMean   int
	BGStddev int
}

const maxCleanBGStddev = 450

// Driver controls an ELAN SPI fingerprint sensor over SPI + companion HID reset.
type Driver struct {
	spi transport.SPITransport
	hid transport.HIDResetter
	rot hw.Rotation

	sensor      SensorEntry
	frameWidth  int
	frameHeight int
	bgImage     []uint16
	calibInfo   CalibInfo
	baseline    *CalibBaseline
	initialized bool

	// Timings can be shortened in tests.
	resetDelay  time.Duration
	frameDelay  time.Duration
	pollDelay   time.Duration
	hvTimeout   time.Duration
	oldTimeout  time.Duration
}

// NewDriver constructs a Driver bound to the given transports and rotation quirk.
func NewDriver(spi transport.SPITransport, hid transport.HIDResetter, rot hw.Rotation) *Driver {
	return &Driver{
		spi:        spi,
		hid:        hid,
		rot:        rot,
		resetDelay: 4 * time.Millisecond,
		frameDelay: hvSensorFrameDelay,
		pollDelay:  waitPollDelay,
		hvTimeout:  hvCaptureTimeout,
		oldTimeout: oldCaptureTimeout,
	}
}

// Sensor returns the identified sensor metadata after Probe or Init.
func (d *Driver) Sensor() SensorEntry { return d.sensor }

// Calibration returns diagnostics from the most recent Init calibration.
func (d *Driver) Calibration() CalibInfo { return d.calibInfo }

// SetBaseline provides a previously verified clean empty-pad calibration
// snapshot to fall back to if a finger is touching the sensor during Init.
func (d *Driver) SetBaseline(b *CalibBaseline) {
	if b == nil {
		d.baseline = nil
		return
	}
	cp := *b
	cp.BGImage = append([]uint16(nil), b.BGImage...)
	d.baseline = &cp
}

// ExportBaseline returns a copy of the current calibration baseline if it was
// captured on a clean empty pad (low background variance).
func (d *Driver) ExportBaseline() *CalibBaseline {
	if !d.initialized || len(d.bgImage) == 0 || d.calibInfo.BGStddev > maxCleanBGStddev {
		return nil
	}
	return &CalibBaseline{
		SensorID: d.sensor.ID,
		GDAC:     d.calibInfo.GDAC,
		BGImage:  append([]uint16(nil), d.bgImage...),
		BGMean:   d.calibInfo.BGMean,
		BGStddev: d.calibInfo.BGStddev,
	}
}

// Close releases underlying SPI and HID resources.
func (d *Driver) Close() error {
	var err1, err2 error
	if d.spi != nil {
		err1 = d.spi.Close()
	}
	if d.hid != nil {
		err2 = d.hid.Close()
	}
	if err1 != nil {
		return err1
	}
	return err2
}

// Low-level SPI command helpers.

func (d *Driver) swReset() error {
	_, err := d.spi.Transfer([]byte{0x31}, 0)
	return err
}

func (d *Driver) startCalib() error {
	_, err := d.spi.Transfer([]byte{0x04}, 0)
	return err
}

func (d *Driver) triggerCapture() error {
	_, err := d.spi.Transfer([]byte{0x01}, 0)
	return err
}

func (d *Driver) selectPage(page uint8) error {
	_, err := d.spi.Transfer([]byte{0x07, page}, 0)
	return err
}

func (d *Driver) singleReadCmd(cmd uint8) (uint8, error) {
	rd, err := d.spi.Transfer([]byte{cmd, 0xff}, 1)
	if err != nil {
		return 0, err
	}
	return rd[0], nil
}

func (d *Driver) readStatus() (uint8, error)  { return d.singleReadCmd(0x03) }
func (d *Driver) readHeight() (uint8, error)  { return d.singleReadCmd(0x08) }
func (d *Driver) readWidth() (uint8, error)   { return d.singleReadCmd(0x09) }
func (d *Driver) readVersion() (uint8, error) { return d.singleReadCmd(0x0a) }

func (d *Driver) readReg(reg uint8) (uint8, error) {
	rd, err := d.spi.Transfer([]byte{reg | 0x40}, 1)
	if err != nil {
		return 0, err
	}
	return rd[0], nil
}

func (d *Driver) writeReg(reg, val uint8) error {
	_, err := d.spi.Transfer([]byte{reg | 0x80, val}, 0)
	return err
}

func (d *Driver) writeRegTable(entries []regEntry) error {
	for _, e := range entries {
		if err := d.writeReg(e.addr, e.value); err != nil {
			return fmt.Errorf("writing reg 0x%02x=0x%02x: %w", e.addr, e.value, err)
		}
	}
	return nil
}

// Probe identifies the sensor safely without writing any calibration registers.
// If doReset is true, it performs the standard HID 0x0E + SW 0x31 reset first
// (required to wake the sensor on cold boot).
func (d *Driver) Probe(ctx context.Context, doReset bool) (*ProbeResult, error) {
	status, err := d.readStatus()
	if err != nil {
		return nil, fmt.Errorf("reading initial status: %w", err)
	}

	if doReset {
		if d.hid != nil {
			if err := d.hid.Reset(); err != nil {
				return nil, fmt.Errorf("HID hardware reset: %w", err)
			}
		}
		if err := d.swReset(); err != nil {
			return nil, fmt.Errorf("SW reset: %w", err)
		}
		if err := sleepCtx(ctx, d.resetDelay); err != nil {
			return nil, err
		}
	}

	h, err := d.readHeight()
	if err != nil {
		return nil, fmt.Errorf("reading height: %w", err)
	}
	w, err := d.readWidth()
	if err != nil {
		return nil, fmt.Errorf("reading width: %w", err)
	}
	reg17, err := d.readReg(0x17)
	if err != nil {
		return nil, fmt.Errorf("reading reg 0x17: %w", err)
	}
	rawVer, err := d.readVersion()
	if err != nil {
		return nil, fmt.Errorf("reading version: %w", err)
	}

	rawH := h + 1
	rawW := w + 1
	sensor, ok := determineSensor(rawH, rawW, reg17, rawVer)
	return &ProbeResult{
		InitialStatus: status,
		RawHeight:     rawH,
		RawWidth:      rawW,
		Reg17:         reg17,
		RawVersion:    rawVer,
		Sensor:        sensor,
		Recognized:    ok,
	}, nil
}

// Init resets, identifies, calibrates the sensor, and captures the baseline background image.
// Calling Init on an already-initialized driver is a no-op so retries within the
// same D-Bus Claim never re-calibrate onto a lifting finger.
func (d *Driver) Init(ctx context.Context) error {
	if d.initialized {
		return nil
	}
	probe, err := d.Probe(ctx, true)
	if err != nil {
		return err
	}
	if !probe.Recognized {
		return fmt.Errorf("unsupported ELAN sensor (%dx%d, ic_version=%d)",
			probe.Sensor.Width, probe.Sensor.Height, probe.Sensor.ICVersion)
	}

	d.sensor = probe.Sensor
	sw, sh := int(d.sensor.Width), int(d.sensor.Height)
	if d.rot.HVFlipped() {
		d.frameWidth = sh
		d.frameHeight = min(sw, maxFrameHeight)
	} else {
		d.frameWidth = sw
		d.frameHeight = min(sh, maxFrameHeight)
	}

	// Second software reset before OTP / calibration.
	if err := d.swReset(); err != nil {
		return fmt.Errorf("second SW reset: %w", err)
	}
	if err := sleepCtx(ctx, d.resetDelay); err != nil {
		return err
	}

	if d.sensor.IsOTP {
		if err := d.initOTP(ctx); err != nil {
			return fmt.Errorf("OTP initialization: %w", err)
		}
	}

	if d.sensor.ID == 0x0e {
		if err := d.calibrateHV(ctx); err != nil {
			return fmt.Errorf("HV calibration: %w", err)
		}
	} else {
		if err := d.calibrateOld(ctx); err != nil {
			return fmt.Errorf("legacy calibration: %w", err)
		}
	}

	bg, err := d.captureRaw(ctx)
	if err != nil {
		return fmt.Errorf("capturing background image: %w", err)
	}
	bgStd := stddevU16(bg)
	// Detect if a finger was touching the sensor during calibration (high ridge
	// variance or GDAC jumped far off the clean empty-pad baseline).
	fingerDuringCalib := bgStd > maxCleanBGStddev
	if !fingerDuringCalib && d.baseline != nil && d.baseline.SensorID == d.sensor.ID && d.sensor.ID == 0x0e {
		gdacDiff := int(d.calibInfo.GDAC) - int(d.baseline.GDAC)
		if gdacDiff < 0 {
			gdacDiff = -gdacDiff
		}
		if gdacDiff > 0x30 {
			fingerDuringCalib = true
		}
	}

	if fingerDuringCalib {
		if d.baseline != nil && d.baseline.SensorID == d.sensor.ID && len(d.baseline.BGImage) == len(bg) && d.sensor.ID == 0x0e {
			// Restore known-good empty-pad GDAC + background immediately so the
			// finger already resting on the pad can be captured right away.
			if err := d.applyHVGDAC(d.baseline.GDAC); err != nil {
				return fmt.Errorf("restoring cached HV GDAC: %w", err)
			}
			d.bgImage = append([]uint16(nil), d.baseline.BGImage...)
			d.calibInfo = CalibInfo{
				GDAC:       d.baseline.GDAC,
				BGMean:     d.baseline.BGMean,
				BGStddev:   d.baseline.BGStddev,
				SensorName: d.sensor.Name,
				FromCache:  true,
			}
			d.initialized = true
			return nil
		}
		// No cached baseline yet: retry calibration a few times while waiting
		// briefly for the finger to lift so we never poison the baseline.
		for attempt := 0; attempt < 15 && bgStd > maxCleanBGStddev; attempt++ {
			if err := sleepCtx(ctx, 150*time.Millisecond); err != nil {
				return err
			}
			if d.sensor.ID == 0x0e {
				if err := d.calibrateHV(ctx); err != nil {
					return fmt.Errorf("HV recalibration: %w", err)
				}
			}
			bg, err = d.captureRaw(ctx)
			if err != nil {
				return fmt.Errorf("recapturing background image: %w", err)
			}
			bgStd = stddevU16(bg)
		}
	}

	d.bgImage = bg
	d.calibInfo.BGMean = meanU16(bg)
	d.calibInfo.BGStddev = bgStd
	d.calibInfo.SensorName = d.sensor.Name
	d.calibInfo.FromCache = false
	d.initialized = true
	return nil
}

func (d *Driver) applyHVGDAC(gdac uint16) error {
	if err := d.selectPage(0); err != nil {
		return err
	}
	if err := d.writeReg(0x00, 0x5a); err != nil {
		return err
	}
	defer func() { _ = d.writeReg(0x00, 0x00) }()
	if err := d.writeReg(0x06, uint8((gdac>>2)&0xff)); err != nil {
		return err
	}
	return d.writeReg(0x07, uint8(gdac&3))
}

func stddevU16(data []uint16) int {
	if len(data) == 0 {
		return 0
	}
	m := float64(meanU16(data))
	var sum float64
	for _, v := range data {
		d := float64(v) - m
		sum += d * d
	}
	return int(math.Round(math.Sqrt(sum / float64(len(data)))))
}

func (d *Driver) initOTP(ctx context.Context) error {
	vref1, err := d.readReg(0x3d)
	if err != nil {
		return err
	}
	if err := d.writeReg(0x3d, vref1&0x3f); err != nil {
		return err
	}
	if err := d.writeReg(0x28, 0x78); err != nil {
		return err
	}

	deadline := time.Now().Add(12 * time.Millisecond)
	var vcmMode uint8
	for {
		if err := ctx.Err(); err != nil {
			return err
		}
		reg28, err := d.readReg(0x28)
		if err != nil {
			return err
		}
		if (reg28 & 0x40) != 0 {
			continue
		}
		reg27, err := d.readReg(0x27)
		if err != nil {
			return err
		}
		if (reg27 & 0x80) != 0 {
			vcmMode = 2
			break
		}
		if (reg27 & 0x06) != 0x06 {
			if time.Now().After(deadline) {
				vcmMode = 2
				break
			}
			continue
		}
		vcmMode = (reg27 & 1) + 1
		dac2, err := d.readReg(0x07)
		if err != nil {
			return err
		}
		if err := d.writeReg(0x07, dac2|0x80); err != nil {
			return err
		}
		if err := d.writeReg(0x0a, 0x97); err != nil {
			return err
		}
		break
	}

	if vcmMode != 0 {
		valB := uint8(0x71)
		valC := uint8(0x49)
		if vcmMode == 2 {
			valB = 0x72
			valC = 0x62
		}
		if err := d.writeReg(0x0b, valB); err != nil {
			return err
		}
		if err := d.writeReg(0x0c, valC); err != nil {
			return err
		}
	}
	return nil
}

// calibrateHV calibrates eFSA80SC (sensor ID 0x0e) using 2-page register tables
// and a binary search over the 10-bit GDAC register (0x06/0x07).
func (d *Driver) calibrateHV(ctx context.Context) error {
	if err := d.selectPage(0); err != nil {
		return err
	}
	if err := d.startCalib(); err != nil {
		return err
	}
	if err := d.writeReg(0x00, 0x5a); err != nil {
		return err
	}
	// Always re-protect volatile registers before leaving calibration.
	defer func() { _ = d.writeReg(0x00, 0x00) }()

	if err := d.writeRegTable(calibTablePage0ID14); err != nil {
		return err
	}
	if err := d.selectPage(1); err != nil {
		return err
	}
	if err := d.writeRegTable(calibTablePage1ID14); err != nil {
		return err
	}
	if err := d.selectPage(0); err != nil {
		return err
	}

	gdac := uint16(0x100)
	step := uint16(0x100)
	bestGDAC := uint16(0)
	bestMeanDiff := 0xffff

	for {
		if err := ctx.Err(); err != nil {
			return err
		}
		if err := d.writeReg(0x06, uint8((gdac>>2)&0xff)); err != nil {
			return err
		}
		if err := d.writeReg(0x07, uint8(gdac&3)); err != nil {
			return err
		}
		raw, err := d.captureHV(ctx)
		if err != nil {
			return err
		}
		mean := meanU16(raw)
		diff := mean - hvCalibrationTargetMean
		if diff < 0 {
			diff = -diff
		}
		if diff < 100 {
			d.calibInfo.GDAC = gdac
			return nil
		}
		if diff < bestMeanDiff {
			bestMeanDiff = diff
			bestGDAC = gdac
		}
		step /= 2
		if step == 0 {
			d.calibInfo.GDAC = bestGDAC
			if err := d.writeReg(0x06, uint8((bestGDAC>>2)&0xff)); err != nil {
				return err
			}
			return d.writeReg(0x07, uint8(bestGDAC&3))
		}
		if mean < hvCalibrationTargetMean {
			gdac -= step
		} else {
			gdac += step
		}
	}
}

func (d *Driver) calibrateOld(ctx context.Context) error {
	if err := d.writeReg(0x00, 0x5a); err != nil {
		return err
	}
	defer func() { _ = d.writeReg(0x00, 0x00) }()

	if err := d.startCalib(); err != nil {
		return err
	}
	if err := sleepCtx(ctx, 1*time.Millisecond); err != nil {
		return err
	}
	if err := d.writeRegTable(legacyCalibTable(d.sensor.ID)); err != nil {
		return err
	}

	raw, err := d.captureOld(ctx)
	if err != nil {
		return err
	}
	dac := uint8(((meanU16(raw) & 0xffff) + 0x80) >> 8)
	if dac > 0x3f {
		dac = 0x3f
	}
	if err := d.writeReg(0x06, dac-0x40); err != nil {
		return err
	}

	raw, err = d.captureOld(ctx)
	if err != nil {
		return err
	}
	if meanU16(raw) >= maxOldStage1CalibMean {
		return ErrFingerOnSensor
	}

	if err := d.writeReg(0x05, 0x6f); err != nil {
		return err
	}

	mid := minOldStage2CalibMean + (maxOldStage2CalibMean-minOldStage2CalibMean)/2
	for retry := 0; retry < 2; retry++ {
		raw, err = d.captureOld(ctx)
		if err != nil {
			return err
		}
		m := meanU16(raw)
		if m >= minOldStage2CalibMean && m <= maxOldStage2CalibMean {
			return nil
		}
		if m < mid {
			dac--
		} else {
			dac++
		}
		if err := d.writeReg(0x06, dac-0x40); err != nil {
			return err
		}
	}
	return ErrFingerOnSensor
}

func (d *Driver) captureRaw(ctx context.Context) ([]uint16, error) {
	if d.sensor.ID == 0x0e {
		return d.captureHV(ctx)
	}
	return d.captureOld(ctx)
}

func (d *Driver) captureHV(ctx context.Context) ([]uint16, error) {
	if err := d.triggerCapture(); err != nil {
		return nil, err
	}
	deadline := time.Now().Add(d.hvTimeout)
	for {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		st, err := d.readStatus()
		if err != nil {
			return nil, err
		}
		if (st & 0x04) != 0 {
			break
		}
		if time.Now().After(deadline) {
			return nil, ErrCaptureTimeout
		}
	}

	w, h := int(d.sensor.Width), int(d.sensor.Height)
	readLen := h * (w*2 + 48)
	rawBytes, err := d.spi.Transfer([]byte{0x10, 0x00}, readLen)
	if err != nil {
		return nil, err
	}

	expectedBytes := w * h * 2
	out := make([]uint16, w*h)
	outPtr := 0
	var val uint16
	for _, b := range rawBytes {
		if b == 0xff {
			continue
		}
		if (outPtr % 2) == 1 {
			val = (val << 8) | uint16(b)
			out[outPtr/2] = val
		} else {
			val = uint16(b)
		}
		outPtr++
		if outPtr == expectedBytes {
			break
		}
	}
	if outPtr != expectedBytes {
		return nil, fmt.Errorf("%w: got %d/%d data bytes", ErrIncompleteFrame, outPtr, expectedBytes)
	}
	return out, nil
}

func (d *Driver) captureOld(ctx context.Context) ([]uint16, error) {
	if err := d.triggerCapture(); err != nil {
		return nil, err
	}
	w, h := int(d.sensor.Width), int(d.sensor.Height)
	out := make([]uint16, w*h)
	deadline := time.Now().Add(d.oldTimeout)

	for line := 0; line < h; line++ {
		for {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			st, err := d.readStatus()
			if err != nil {
				return nil, err
			}
			if (st & 0x04) != 0 {
				break
			}
			if time.Now().After(deadline) {
				return nil, ErrCaptureTimeout
			}
		}
		rd, err := d.spi.Transfer([]byte{0x10, 0x00}, w*2)
		if err != nil {
			return nil, err
		}
		for col := 0; col < w; col++ {
			high := uint16(rd[col*2])
			low := uint16(rd[col*2+1])
			out[line*w+col] = (high << 8) | low
		}
	}
	return out, nil
}

// Capture captures one fingerprint image using press mode on square area
// sensors (such as eFSA80SC 80x80) or swipe mode on narrow strip sensors.
func (d *Driver) Capture(ctx context.Context, onEvent func(CaptureEvent)) (*Image, error) {
	if !d.initialized {
		if err := d.Init(ctx); err != nil {
			return nil, err
		}
	}
	if d.sensor.Width == d.sensor.Height {
		return d.CapturePress(ctx, 3, onEvent)
	}
	return d.CaptureSwipe(ctx, onEvent)
}

// CaptureSwipe waits for a finger swipe, captures and stitches the swipe frames,
// and waits for finger removal before returning the standardized grayscale image.
func (d *Driver) CaptureSwipe(ctx context.Context, onEvent func(CaptureEvent)) (*Image, error) {
	if !d.initialized {
		if err := d.Init(ctx); err != nil {
			return nil, err
		}
	}

	sw, sh := int(d.sensor.Width), int(d.sensor.Height)

	// 1. Wait for finger down (debounced).
	debounce := 0
	for debounce < minFramesDebounce {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			return nil, err
		}
		g, _, _ := guessImage(raw, d.bgImage, sw, sh, d.frameWidth, d.frameHeight, d.rot)
		if g == guessFingerprint {
			debounce++
		} else if g == guessEmpty {
			debounce = 0
		}
		if debounce < minFramesDebounce {
			if err := sleepCtx(ctx, d.pollDelay); err != nil {
				return nil, err
			}
		}
	}

	if onEvent != nil {
		onEvent(EventFingerPresent)
	}

	// 2. Collect swipe frames.
	// Note: elanspi.c prepends frames to a GSList and skips the head element
	// (the last captured frame, often trailing edge noise). We keep the exact
	// same ordering by prepending (or reversing after collection).
	var collected []*frame
	var prevFrame []uint16
	emptyCounter := 0
	var swipeErr error

	for {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			return nil, err
		}
		g, _, _ := guessImage(raw, d.bgImage, sw, sh, d.frameWidth, d.frameHeight, d.rot)

		done := false
		switch g {
		case guessUnknown:
			// ignore transient frame
		case guessEmpty:
			emptyCounter++
			if emptyCounter > 1 {
				if len(collected) < minFramesSwipe {
					swipeErr = ErrSwipeTooShort
				}
				done = true
			}
		case guessFingerprint:
			if emptyCounter > 0 && len(collected) > 0 {
				collected = nil
				prevFrame = nil
				emptyCounter = 0
			}
			if len(collected) > maxFramesSwipe {
				done = true
				break
			}
			correctWithBG(raw, d.bgImage)
			if len(collected) > 0 {
				diff := frameDiffStddevSq(raw, prevFrame)
				if diff < minFrameToFrameDiff {
					break
				}
			}
			proc := processFrame(raw, sw, sh, d.frameWidth, d.frameHeight, d.rot)
			collected = append(collected, &frame{
				width:  d.frameWidth,
				height: d.frameHeight,
				data:   proc,
			})
			prevFrame = raw
		}

		if done {
			break
		}
		if d.sensor.ID == 0x0e {
			if err := sleepCtx(ctx, d.frameDelay); err != nil {
				return nil, err
			}
		}
	}

	// 3. Wait for finger up (debounced) before reporting removal.
	debounce = 0
	for debounce < minFramesDebounce {
		if err := ctx.Err(); err != nil {
			break
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			break
		}
		g, _, _ := guessImage(raw, d.bgImage, sw, sh, d.frameWidth, d.frameHeight, d.rot)
		if g == guessEmpty {
			debounce++
		} else if g == guessFingerprint {
			debounce = 0
		}
		if debounce < minFramesDebounce {
			if err := sleepCtx(ctx, d.pollDelay); err != nil {
				break
			}
		}
	}

	if onEvent != nil {
		onEvent(EventFingerRemoved)
	}

	if swipeErr != nil {
		return nil, swipeErr
	}
	if len(collected) < minFramesSwipe {
		return nil, ErrSwipeTooShort
	}

	// Match libfprint's g_slist_prepend + g_slist_nth(..., 1): reverse order and
	// discard the most recently captured trailing frame.
	n := len(collected) - swipeFramesDiscard
	reversed := make([]*frame, n)
	for i := 0; i < n; i++ {
		reversed[i] = collected[n-1-i]
	}

	img := StitchFrames(reversed)
	return img, nil
}

func sleepCtx(ctx context.Context, d time.Duration) error {
	if d <= 0 {
		return ctx.Err()
	}
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-t.C:
		return nil
	}
}
