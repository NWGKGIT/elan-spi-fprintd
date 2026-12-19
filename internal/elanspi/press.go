package elanspi

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sort"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
)

// ErrFingerNotCentered indicates the finger did not cover enough of the 80x80
// area sensor before lifting.
var ErrFingerNotCentered = errors.New("finger not centered on sensor")

// CapturePress waits for a finger touch (flat press, no swiping), waits for
// solid pad coverage across the 80x80 area sensor, averages `avgFrames`
// consecutive frames to suppress capacitive noise, waits for finger lift, and
// returns a locally contrast-normalized 8-bit grayscale image.
func (d *Driver) CapturePress(ctx context.Context, avgFrames int, onEvent func(CaptureEvent)) (*Image, error) {
	if !d.initialized {
		if err := d.Init(ctx); err != nil {
			return nil, err
		}
	}
	if avgFrames < 1 {
		avgFrames = 3
	}

	sw, sh := int(d.sensor.Width), int(d.sensor.Height)

	// 1. Wait for finger touch (debounced 2 frames).
	debounce := 0
	for debounce < minFramesDebounce {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			return nil, err
		}
		if fullFramePresence(raw, d.bgImage, sw, sh) >= 1 {
			debounce++
		} else {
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

	// 2. Wait briefly for full-pad contact: strongly prefer all 4 quadrants
	// active (flat press), falling back to 3 quadrants after 220ms so we never
	// snap a partial corner touch while the finger is still landing.
	settleStart := time.Now()
	settleDeadline := settleStart.Add(800 * time.Millisecond)
	bestQuadCount := 0
	var settledFrames [][]uint16
	var fallbackFrames [][]uint16

	for time.Now().Before(settleDeadline) {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			return nil, err
		}
		quads := fullFramePresence(raw, d.bgImage, sw, sh)
		if quads == 0 {
			// Finger lifted early.
			break
		}
		if quads > bestQuadCount {
			bestQuadCount = quads
		}
		if quads == 4 {
			if len(settledFrames) == 0 {
				if err := sleepCtx(ctx, 35*time.Millisecond); err != nil {
					return nil, err
				}
			}
			correctWithBG(raw, d.bgImage)
			settledFrames = append(settledFrames, raw)
			if len(settledFrames) >= avgFrames {
				break
			}
		} else if quads >= 3 && time.Since(settleStart) >= 220*time.Millisecond {
			correctWithBG(raw, d.bgImage)
			fallbackFrames = append(fallbackFrames, raw)
			if len(fallbackFrames) >= avgFrames {
				break
			}
		}
		if d.sensor.ID == 0x0e {
			if err := sleepCtx(ctx, d.frameDelay); err != nil {
				return nil, err
			}
		}
	}
	if len(settledFrames) == 0 {
		settledFrames = fallbackFrames
	}

	// 3. Wait for finger lift (debounced 2 empty frames).
	debounce = 0
	for debounce < minFramesDebounce {
		if err := ctx.Err(); err != nil {
			break
		}
		raw, err := d.captureRaw(ctx)
		if err != nil {
			break
		}
		if fullFramePresence(raw, d.bgImage, sw, sh) == 0 {
			debounce++
		} else {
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

	if len(settledFrames) == 0 {
		if bestQuadCount > 0 {
			return nil, ErrFingerNotCentered
		}
		return nil, ErrSwipeTooShort
	}

	// Average all settled full-coverage frames to suppress sensor speckle.
	acc := make([]uint64, sw*sh)
	for _, fr := range settledFrames {
		for i, v := range fr {
			acc[i] += uint64(v)
		}
	}
	avg := make([]uint16, sw*sh)
	for i, s := range acc {
		avg[i] = uint16(s / uint64(len(settledFrames)))
	}

	outW, outH := sw, sh
	if d.rot.HVFlipped() {
		outW, outH = sh, sw
	}

	proc := processFullFrame(avg, sw, sh, outW, outH, d.rot)
	img := &Image{Width: outW, Height: outH, Data: proc}
	SmoothGaussianLight(img)
	standardizeImage(img, false)
	img = LocalNormalize(img, 8)
	return img, nil
}

// fullFramePresence counts how many of the 4 quadrants of the sensor have real
// finger contact (above-background signal with ridge variance).
func fullFramePresence(raw, bg []uint16, sw, sh int) int {
	halfW, halfH := sw/2, sh/2
	active := 0
	for qy := 0; qy < 2; qy++ {
		for qx := 0; qx < 2; qx++ {
			y0, y1 := qy*halfH, (qy+1)*halfH
			x0, x1 := qx*halfW, (qx+1)*halfW
			n := int64((y1 - y0) * (x1 - x0))
			var mean int64
			invalid := 0
			for y := y0; y < y1; y++ {
				row := y * sw
				for x := x0; x < x1; x++ {
					idx := row + x
					if raw[idx] < bg[idx] {
						invalid++
					} else {
						mean += int64(raw[idx] - bg[idx])
					}
				}
			}
			mean /= n
			var sq int64
			for y := y0; y < y1; y++ {
				row := y * sw
				for x := x0; x < x1; x++ {
					idx := row + x
					var diff int64
					if raw[idx] >= bg[idx] {
						diff = int64(raw[idx] - bg[idx])
					}
					d := diff - mean
					sq += d * d
				}
			}
			sq /= n
			invalidPct := (100 * invalid) / int(n)
			if invalidPct < 10 && sq > 450*450 {
				active++
			}
		}
	}
	return active
}

func processFullFrame(dataIn []uint16, sensorW, sensorH, outW, outH int, rot hw.Rotation) []uint8 {
	n := outW * outH
	rotated := make([]uint16, n)
	idx := 0
	for y := 0; y < outH; y++ {
		for x := 0; x < outW; x++ {
			rotated[idx] = lookupRotated(dataIn, sensorW, sensorH, rot, y, x)
			idx++
		}
	}
	sorted := make([]uint16, n)
	copy(sorted, rotated)
	sort.Slice(sorted, func(i, j int) bool { return sorted[i] < sorted[j] })

	// Clip extreme 2% outlier pixels and stretch cleanly to [0, 255].
	lo := int(sorted[n*2/100])
	hi := int(sorted[n*98/100])
	if hi <= lo {
		hi = lo + 1
	}

	out := make([]uint8, n)
	for i, v := range rotated {
		scaled := (int(v) - lo) * 255 / (hi - lo)
		if scaled < 0 {
			scaled = 0
		} else if scaled > 255 {
			scaled = 255
		}
		out[i] = uint8(scaled)
	}
	return out
}

// LocalNormalize applies sliding-window local mean/variance normalization
// (using summed-area tables in O(W*H)) to remove uneven finger pressure
// shading across the 4mm capacitive pad.
func LocalNormalize(img *Image, rad int) *Image {
	w, h := img.Width, img.Height
	stride := w + 1
	sat := make([]float64, (h+1)*stride)
	sat2 := make([]float64, (h+1)*stride)

	for y := 0; y < h; y++ {
		var rowSum, rowSum2 float64
		for x := 0; x < w; x++ {
			v := float64(img.Data[y*w+x])
			rowSum += v
			rowSum2 += v * v
			idx := (y+1)*stride + (x + 1)
			sat[idx] = sat[y*stride+(x+1)] + rowSum
			sat2[idx] = sat2[y*stride+(x+1)] + rowSum2
		}
	}

	out := make([]uint8, w*h)
	for y := 0; y < h; y++ {
		y0 := max(0, y-rad)
		y1 := min(h-1, y+rad)
		for x := 0; x < w; x++ {
			x0 := max(0, x-rad)
			x1 := min(w-1, x+rad)
			cnt := float64((y1 - y0 + 1) * (x1 - x0 + 1))

			a := (y1+1)*stride + (x1 + 1)
			b := y0*stride + (x1 + 1)
			c := (y1+1)*stride + x0
			d := y0*stride + x0

			sum := sat[a] - sat[b] - sat[c] + sat[d]
			sum2 := sat2[a] - sat2[b] - sat2[c] + sat2[d]

			mean := sum / cnt
			variance := sum2/cnt - mean*mean
			if variance < 1.0 {
				variance = 1.0
			}
			std := math.Sqrt(variance)
			if std < 15.0 {
				std = 15.0
			}
			z := (float64(img.Data[y*w+x])-mean)/std*55.0 + 128.0
			if z < 0 {
				z = 0
			} else if z > 255 {
				z = 255
			}
			out[y*w+x] = uint8(z)
		}
	}
	return &Image{Width: w, Height: h, Data: out}
}

// SmoothGaussianLight applies a gentle sigma~0.8 (radius 2) separable Gaussian
// filter suitable for native 80x80 area captures without over-blurring fine pores.
func SmoothGaussianLight(img *Image) {
	kern := [5]uint32{1, 4, 6, 4, 1}
	w, h := img.Width, img.Height
	tmp := make([]uint8, w*h)

	for y := 0; y < h; y++ {
		row := y * w
		for x := 0; x < w; x++ {
			var acc, wsum uint32
			for k := -2; k <= 2; k++ {
				xx := x + k
				if xx < 0 || xx >= w {
					continue
				}
				kw := kern[k+2]
				acc += kw * uint32(img.Data[row+xx])
				wsum += kw
			}
			tmp[row+x] = uint8(acc / wsum)
		}
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			var acc, wsum uint32
			for k := -2; k <= 2; k++ {
				yy := y + k
				if yy < 0 || yy >= h {
					continue
				}
				kw := kern[k+2]
				acc += kw * uint32(tmp[yy*w+x])
				wsum += kw
			}
			img.Data[y*w+x] = uint8(acc / wsum)
		}
	}
}

// Upscale2x bilinearly upscales an Image by 2x (e.g. 80x80 -> 160x160).
func Upscale2x(img *Image) *Image {
	nw, nh := img.Width*2, img.Height*2
	out := make([]uint8, nw*nh)
	for y := 0; y < nh; y++ {
		sy := float64(y) * 0.5
		y0 := int(sy)
		y1 := min(y0+1, img.Height-1)
		fy := sy - float64(y0)
		for x := 0; x < nw; x++ {
			sx := float64(x) * 0.5
			x0 := int(sx)
			x1 := min(x0+1, img.Width-1)
			fx := sx - float64(x0)

			p00 := float64(img.Data[y0*img.Width+x0])
			p10 := float64(img.Data[y0*img.Width+x1])
			p01 := float64(img.Data[y1*img.Width+x0])
			p11 := float64(img.Data[y1*img.Width+x1])
			v := (p00*(1-fx)+p10*fx)*(1-fy) + (p01*(1-fx)+p11*fx)*fy
			out[y*nw+x] = uint8(math.Round(v))
		}
	}
	return &Image{Width: nw, Height: nh, Data: out}
}

// ActiveBounds reports the mean/stddev of the top half vs bottom half of an 80x80
// capture so we can verify whether the entire 80x80 array is physically active.
func ActiveBounds(img *Image) string {
	w, h := img.Width, img.Height
	halfStats := func(y0, y1 int) (mean, std float64) {
		var sum float64
		n := float64((y1 - y0) * w)
		for y := y0; y < y1; y++ {
			for x := 0; x < w; x++ {
				sum += float64(img.Data[y*w+x])
			}
		}
		mean = sum / n
		var v float64
		for y := y0; y < y1; y++ {
			for x := 0; x < w; x++ {
				d := float64(img.Data[y*w+x]) - mean
				v += d * d
			}
		}
		return mean, math.Sqrt(v / n)
	}
	m1, s1 := halfStats(0, h/2)
	m2, s2 := halfStats(h/2, h)
	return fmt.Sprintf("top(mean=%.0f,std=%.1f) bot(mean=%.0f,std=%.1f)", m1, s1, m2, s2)
}
