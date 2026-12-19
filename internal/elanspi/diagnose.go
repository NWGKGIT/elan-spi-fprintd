package elanspi

import (
	"context"
	"fmt"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
)

// RawSwipe holds the background-corrected 16-bit sensor frames of one swipe so
// different rotation quirks and stitching parameters can be benchmarked offline
// on identical captures.
type RawSwipe struct {
	SensorWidth  int
	SensorHeight int
	Frames       [][]uint16
}

// StitchReport summarizes how a RawSwipe stitched under a candidate rotation.
type StitchReport struct {
	Rotation hw.Rotation
	Image    *Image
	ErrFwd   uint64
	ErrRev   uint64
	Reverse  bool
	Height   int
}

// CaptureRawSwipe captures one swipe and returns the raw background-corrected
// 16-bit sensor frames (before rotation/stitching).
func (d *Driver) CaptureRawSwipe(ctx context.Context, onEvent func(CaptureEvent)) (*RawSwipe, error) {
	if !d.initialized {
		if err := d.Init(ctx); err != nil {
			return nil, err
		}
	}

	sw, sh := int(d.sensor.Width), int(d.sensor.Height)

	// Wait for finger down (debounced).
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

	var collected [][]uint16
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
				if frameDiffStddevSq(raw, prevFrame) < minFrameToFrameDiff {
					break
				}
			}
			collected = append(collected, raw)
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

	return &RawSwipe{
		SensorWidth:  sw,
		SensorHeight: sh,
		Frames:       collected,
	}, nil
}

// StitchWithRotation stitches a RawSwipe using any candidate rotation quirk and
// returns full overlap diagnostics.
func StitchWithRotation(rs *RawSwipe, rot hw.Rotation) (*StitchReport, error) {
	if len(rs.Frames) <= swipeFramesDiscard {
		return nil, fmt.Errorf("not enough frames (%d)", len(rs.Frames))
	}
	sw, sh := rs.SensorWidth, rs.SensorHeight
	var fw, fh int
	if rot.HVFlipped() {
		fw = sh
		fh = min(sw, maxFrameHeight)
	} else {
		fw = sw
		fh = min(sh, maxFrameHeight)
	}

	n := len(rs.Frames) - swipeFramesDiscard
	frames := make([]*frame, n)
	for i := 0; i < n; i++ {
		raw := rs.Frames[n-1-i]
		proc := processFrame(raw, sw, sh, fw, fh, rot)
		frames[i] = &frame{width: fw, height: fh, data: proc}
	}

	imgW := (fw * 3) / 2
	errFwd := estimateMovement(frames, false)
	errRev := estimateMovement(frames, true)
	if errFwd < errRev {
		estimateMovement(frames, false)
	}

	frames[0].deltaX = 0
	frames[0].deltaY = 0
	height := 0
	for _, fr := range frames {
		height += fr.deltaY
	}
	reverse := false
	if height < 0 {
		reverse = true
		height = -height
	}
	height += fh

	img := &Image{
		Width:  imgW,
		Height: height,
		Data:   make([]uint8, imgW*height),
	}
	y := 0
	if reverse {
		y = height - fh
	}
	x := (imgW - fw) / 2
	for _, fr := range frames {
		y += fr.deltaY
		x += fr.deltaX
		blitFrame(img, fr, x, y)
	}
	SmoothGaussian(img)
	standardizeImage(img, !reverse)

	return &StitchReport{
		Rotation: rot,
		Image:    img,
		ErrFwd:   errFwd,
		ErrRev:   errRev,
		Reverse:  reverse,
		Height:   height,
	}, nil
}
