package elanspi

import (
	"bufio"
	"bytes"
	"fmt"
	"io"
	"math"
	"os"
	"sort"
	"strconv"
	"strings"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
)

// Image is an 8-bit grayscale fingerprint image.
type Image struct {
	Width  int
	Height int
	Data   []uint8
}

// frame represents one normalized swipe stripe plus its estimated displacement.
type frame struct {
	width  int
	height int
	data   []uint8
	deltaX int
	deltaY int
}

// lookupRotated reads pixel (y, x) in rotated coordinates from a raw sensor frame.
func lookupRotated(data []uint16, sensorW, sensorH int, rot hw.Rotation, y, x int) uint16 {
	x1, y1 := x, y
	switch rot {
	case hw.Rotation180:
		x1 = sensorW - x - 1
		y1 = sensorH - y - 1
	case hw.Rotation90Left:
		x1 = y
		y1 = sensorW - x - 1
	case hw.Rotation90Right:
		x1 = sensorH - y - 1
		y1 = x
	}
	return data[y1*sensorW+x1]
}

// correctWithBG subtracts bg from raw in place, clamping negative values to 0.
// Returns the count of clamped pixels.
func correctWithBG(raw, bg []uint16) int {
	invalid := 0
	for i := range raw {
		if raw[i] < bg[i] {
			invalid++
			raw[i] = 0
		} else {
			raw[i] -= bg[i]
		}
	}
	return invalid
}

type guessResult int

const (
	guessFingerprint guessResult = iota
	guessEmpty
	guessUnknown
)

const (
	minEmptyInvalidPercent = 6
	maxRealInvalidPercent  = 3
	minRealStddevSq        = 592 * 592
	maxEmptyStddevSq       = 350 * 350
)

func guessImage(raw, bg []uint16, sensorW, sensorH, frameW, frameH int, rot hw.Rotation) (guessResult, int64, int) {
	imgCopy := make([]uint16, len(raw))
	copy(imgCopy, raw)

	invalid := correctWithBG(imgCopy, bg)
	invalidPct := (100 * invalid) / (sensorW * sensorH)

	var mean int64
	for j := 0; j < frameH; j++ {
		for i := 0; i < frameW; i++ {
			mean += int64(lookupRotated(imgCopy, sensorW, sensorH, rot, j, i))
		}
	}
	mean /= int64(frameW * frameH)

	var sqStddev int64
	for j := 0; j < frameH; j++ {
		for i := 0; i < frameW; i++ {
			k := int64(lookupRotated(imgCopy, sensorW, sensorH, rot, j, i)) - mean
			sqStddev += k * k
		}
	}
	sqStddev /= int64(frameW * frameH)

	isFP, isEmpty := 0, 0
	if invalidPct < maxRealInvalidPercent {
		isFP++
	}
	if invalidPct > minEmptyInvalidPercent {
		isEmpty++
	}
	if sqStddev > minRealStddevSq {
		isFP++
	}
	if sqStddev < maxEmptyStddevSq {
		isEmpty++
	}

	if isFP > isEmpty {
		return guessFingerprint, sqStddev, invalidPct
	}
	if isEmpty > isFP {
		return guessEmpty, sqStddev, invalidPct
	}
	return guessUnknown, sqStddev, invalidPct
}

// processFrame rotates and applies the 4-point percentile stretch (0/30/65/100%)
// matching libfprint's elanspi_process_frame.
func processFrame(dataIn []uint16, sensorW, sensorH, frameW, frameH int, rot hw.Rotation) []uint8 {
	frameSize := frameW * frameH
	sorted := make([]uint16, frameSize)
	idx := 0
	for y := 0; y < frameH; y++ {
		for x := 0; x < frameW; x++ {
			sorted[idx] = lookupRotated(dataIn, sensorW, sensorH, rot, y, x)
			idx++
		}
	}
	sort.Slice(sorted, func(i, j int) bool { return sorted[i] < sorted[j] })

	lvl0 := int(sorted[0])
	lvl1 := int(sorted[frameSize*3/10])
	lvl2 := int(sorted[frameSize*65/100])
	lvl3 := int(sorted[frameSize-1])

	if lvl1 < lvl0+1 {
		lvl1 = lvl0 + 1
	}
	if lvl2 < lvl1+1 {
		lvl2 = lvl1 + 1
	}
	if lvl3 < lvl2+1 {
		lvl3 = lvl2 + 1
	}

	out := make([]uint8, frameSize)
	idx = 0
	for y := 0; y < frameH; y++ {
		for x := 0; x < frameW; x++ {
			px := int(lookupRotated(dataIn, sensorW, sensorH, rot, y, x))
			var v int
			switch {
			case px < lvl0:
				v = 0
			case px > lvl3:
				v = 255
			case px < lvl1:
				v = (px - lvl0) * 99 / (lvl1 - lvl0)
			case px < lvl2:
				v = 99 + ((px - lvl1) * 56 / (lvl2 - lvl1))
			default:
				v = 155 + ((px - lvl2) * 100 / (lvl3 - lvl2))
			}
			if v < 0 {
				v = 0
			} else if v > 255 {
				v = 255
			}
			out[idx] = uint8(v)
			idx++
		}
	}
	return out
}

func frameDiffStddevSq(a, b []uint16) int64 {
	n := len(a)
	if n == 0 {
		return 0
	}
	var mean int64
	for i := 0; i < n; i++ {
		d := int64(a[i]) - int64(b[i])
		if d < 0 {
			d = -d
		}
		mean += d
	}
	mean /= int64(n)

	var sq int64
	for i := 0; i < n; i++ {
		d := int64(a[i]) - int64(b[i])
		if d < 0 {
			d = -d
		}
		k := d - mean
		sq += k * k
	}
	return sq / int64(n)
}

func meanU16(data []uint16) int {
	if len(data) == 0 {
		return 0
	}
	var total int64
	for _, v := range data {
		total += int64(v)
	}
	return int(total / int64(len(data)))
}

// SmoothGaussian applies the separable sigma~1.2 (radius 3) Gaussian smoothing
// pass from the elanspi-3104-sigfm patch to suppress sensor noise speckle.
func SmoothGaussian(img *Image) {
	kern := [7]uint32{34, 111, 218, 298, 218, 111, 34}
	w, h := img.Width, img.Height
	tmp := make([]uint8, w*h)

	for y := 0; y < h; y++ {
		row := y * w
		for x := 0; x < w; x++ {
			var acc, wsum uint32
			for k := -3; k <= 3; k++ {
				xx := x + k
				if xx < 0 || xx >= w {
					continue
				}
				kw := kern[k+3]
				acc += kw * uint32(img.Data[row+xx])
				wsum += kw
			}
			tmp[row+x] = uint8(acc / wsum)
		}
	}

	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			var acc, wsum uint32
			for k := -3; k <= 3; k++ {
				yy := y + k
				if yy < 0 || yy >= h {
					continue
				}
				kw := kern[k+3]
				acc += kw * uint32(tmp[yy*w+x])
				wsum += kw
			}
			img.Data[y*w+x] = uint8(acc / wsum)
		}
	}
}

// standardize flips (when flipHV is true) and inverts pixel polarity (255 - px)
// to match libfprint's fp_image_standardize behavior before SIGFM extraction.
func standardizeImage(img *Image, flipHV bool) {
	if flipHV {
		n := len(img.Data)
		for i := 0; i < n/2; i++ {
			j := n - 1 - i
			img.Data[i], img.Data[j] = img.Data[j], img.Data[i]
		}
	}
	for i, v := range img.Data {
		img.Data[i] = 255 - v
	}
}

// WritePGM writes an 8-bit binary PGM (P5) file for offline inspection/benchmarking.
func WritePGM(path string, img *Image) error {
	var buf bytes.Buffer
	fmt.Fprintf(&buf, "P5\n%d %d\n255\n", img.Width, img.Height)
	buf.Write(img.Data)
	return os.WriteFile(path, buf.Bytes(), 0600)
}

// ReadPGM reads an 8-bit binary PGM (P5) image.
func ReadPGM(path string) (*Image, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer f.Close()

	br := bufio.NewReader(f)
	tokens := make([]string, 0, 4)
	for len(tokens) < 4 {
		line, err := br.ReadString('\n')
		if err != nil && err != io.EOF {
			return nil, err
		}
		if idx := strings.IndexByte(line, '#'); idx >= 0 {
			line = line[:idx]
		}
		tokens = append(tokens, strings.Fields(line)...)
		if err == io.EOF {
			break
		}
	}
	if len(tokens) < 4 || tokens[0] != "P5" {
		return nil, fmt.Errorf("%s: unsupported or invalid PGM header", path)
	}
	w, err1 := strconv.Atoi(tokens[1])
	h, err2 := strconv.Atoi(tokens[2])
	maxv, err3 := strconv.Atoi(tokens[3])
	if err1 != nil || err2 != nil || err3 != nil || w <= 0 || h <= 0 || maxv != 255 {
		return nil, fmt.Errorf("%s: invalid PGM dimensions/maxval", path)
	}
	data := make([]uint8, w*h)
	if _, err := io.ReadFull(br, data); err != nil {
		return nil, fmt.Errorf("%s: reading pixel data: %w", path, err)
	}
	return &Image{Width: w, Height: h, Data: data}, nil
}

// StitchFrames estimates inter-frame movement and assembles swipe stripes into
// a smoothed, standardized grayscale fingerprint image.
// Exact port of libfprint's fpi-assembling.c + elanspi-3104-sigfm.patch.
func StitchFrames(frames []*frame) *Image {
	if len(frames) == 0 {
		return nil
	}
	fw := frames[0].width
	fh := frames[0].height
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
	// fpi_assemble_frames sets H_FLIPPED | V_FLIPPED when !reverse, plus COLORS_INVERTED.
	standardizeImage(img, !reverse)
	return img
}

func calcOverlapError(first, second *frame, dx, dy int) uint64 {
	absDX := dx
	if absDX < 0 {
		absDX = -absDX
	}
	width := first.width - absDX
	height := first.height - dy
	if width <= 0 || height <= 0 {
		return math.MaxUint64
	}

	x1Start, x2Start := dx, 0
	if dx < 0 {
		x1Start = 0
		x2Start = -dx
	}

	var errSum uint64
	for i := 0; i < height; i++ {
		r1 := i * first.width
		r2 := (dy + i) * second.width
		for j := 0; j < width; j++ {
			v1 := first.data[r1+x1Start+j]
			v2 := second.data[r2+x2Start+j]
			if v1 > v2 {
				errSum += uint64(v1 - v2)
			} else {
				errSum += uint64(v2 - v1)
			}
		}
	}
	errSum *= uint64(first.height * first.width)
	errSum /= uint64(height * width)
	return errSum
}

func findOverlap(first, second *frame) (dxOut, dyOut int, minErr uint64) {
	minErr = uint64(255 * first.height * first.width)
	for dy := 2; dy < first.height; dy++ {
		for dx := -8; dx < 8; dx++ {
			e := calcOverlapError(first, second, dx, dy)
			if e < minErr {
				minErr = e
				dxOut = -dx
				dyOut = dy
			}
		}
	}
	return dxOut, dyOut, minErr
}

func estimateMovement(frames []*frame, reverse bool) uint64 {
	if len(frames) < 2 {
		return 0
	}
	var total uint64
	prev := frames[0]
	for i := 1; i < len(frames); i++ {
		cur := frames[i]
		if reverse {
			dx, dy, e := findOverlap(prev, cur)
			cur.deltaX = -dx
			cur.deltaY = -dy
			total += e
		} else {
			dx, dy, e := findOverlap(cur, prev)
			cur.deltaX = dx
			cur.deltaY = dy
			total += e
		}
		prev = cur
	}
	return total / uint64(len(frames))
}

func blitFrame(img *Image, fr *frame, x, y int) {
	ix1, fx1 := x, 0
	if x < 0 {
		ix1 = 0
		fx1 = -x
	}
	iy1, fy1 := y, 0
	if y < 0 {
		iy1 = 0
		fy1 = -y
	}
	for fy, iy := fy1, iy1; fy < fr.height && iy < img.Height; fy, iy = fy+1, iy+1 {
		for fx, ix := fx1, ix1; fx < fr.width && ix < img.Width; fx, ix = fx+1, ix+1 {
			img.Data[ix+iy*img.Width] = fr.data[fy*fr.width+fx]
		}
	}
}
