package sigfm

import (
	"math"
	"sort"
)

// SIFT parameters matching OpenCV cv::SIFT::create() defaults.
const (
	siftOctaveLayers     = 3
	siftSigma            = 1.6
	siftInitSigma        = 0.5
	siftContrastThresh   = 0.04
	siftEdgeThresh       = 10.0
	siftMaxInterpSteps   = 5
	siftImgBorder        = 5
	siftOriHistBins      = 36
	siftOriSigFactor     = 1.5
	siftOriRadiusFactor  = 3.0
	siftOriPeakRatio     = 0.8
	siftDescrWidth       = 4
	siftDescrHistBins    = 8
	siftDescrScaleFactor = 3.0
	siftDescrMagThresh   = 0.2
	siftDescrDim         = siftDescrWidth * siftDescrWidth * siftDescrHistBins // 128
)

// Keypoint is a single SIFT feature extracted from a fingerprint image.
type Keypoint struct {
	X          float32
	Y          float32
	Descriptor [siftDescrDim]uint8
}

// Template holds all SIFT keypoints extracted from one stitched fingerprint capture.
type Template struct {
	Keypoints []Keypoint
}

type rawKeypoint struct {
	x      float64 // coordinates in octave image space
	y      float64
	octave int
	layer  int
	scale  float64 // sigma within octave
	angle  float64 // degrees [0, 360)
	resp   float64
}

type floatImg struct {
	w, h int
	data []float32
}

func newFloatImg(w, h int) floatImg {
	return floatImg{w: w, h: h, data: make([]float32, w*h)}
}

func (im floatImg) at(x, y int) float32 {
	return im.data[y*im.w+x]
}

// Extract computes SIFT keypoints and 128-dim descriptors from an 8-bit grayscale image.
func Extract(pix []uint8, width, height int) *Template {
	if width < 16 || height < 16 || len(pix) < width*height {
		return &Template{}
	}

	// Build doubled base image (octave -1) like OpenCV SIFT so small 120px
	// fingerprint strips yield dense, repeatable ridge keypoints.
	base := createInitialImage(pix, width, height)

	minDim := min(base.w, base.h)
	nOctaves := int(math.Round(math.Log2(float64(minDim)))) - 2
	if nOctaves < 1 {
		nOctaves = 1
	}
	if nOctaves > 5 {
		nOctaves = 5
	}

	gaussPyr := buildGaussianPyramid(base, nOctaves)
	dogPyr := buildDoGPyramid(gaussPyr)

	rawKPs := findScaleSpaceExtrema(gaussPyr, dogPyr)
	// Cap extreme outlier counts while keeping highest-response keypoints.
	const maxKeypoints = 600
	if len(rawKPs) > maxKeypoints {
		sort.Slice(rawKPs, func(i, j int) bool {
			return math.Abs(rawKPs[i].resp) > math.Abs(rawKPs[j].resp)
		})
		rawKPs = rawKPs[:maxKeypoints]
	}

	kps := make([]Keypoint, 0, len(rawKPs))
	for _, rk := range rawKPs {
		desc := computeDescriptor(gaussPyr[rk.octave][rk.layer], rk.x, rk.y, rk.scale, rk.angle)
		// Convert coordinates from octave space back to original (undoubled) image space.
		// Octave 0 is the 2x doubled image, so scale factor is 2^(octave - 1).
		coordScale := math.Ldexp(1.0, rk.octave-1)
		kps = append(kps, Keypoint{
			X:          float32(rk.x * coordScale),
			Y:          float32(rk.y * coordScale),
			Descriptor: desc,
		})
	}

	return &Template{Keypoints: kps}
}

func createInitialImage(pix []uint8, w, h int) floatImg {
	dw, dh := w*2, h*2
	dbl := newFloatImg(dw, dh)
	// Bilinear 2x upsample normalized to [0, 1].
	for y := 0; y < dh; y++ {
		sy := float64(y) * 0.5
		y0 := int(sy)
		y1 := min(y0+1, h-1)
		fy := float32(sy - float64(y0))
		for x := 0; x < dw; x++ {
			sx := float64(x) * 0.5
			x0 := int(sx)
			x1 := min(x0+1, w-1)
			fx := float32(sx - float64(x0))

			p00 := float32(pix[y0*w+x0])
			p10 := float32(pix[y0*w+x1])
			p01 := float32(pix[y1*w+x0])
			p11 := float32(pix[y1*w+x1])

			top := p00 + fx*(p10-p00)
			bot := p01 + fx*(p11-p01)
			dbl.data[y*dw+x] = (top + fy*(bot-top)) / 255.0
		}
	}

	sigDiff := math.Sqrt(max(siftSigma*siftSigma-4.0*siftInitSigma*siftInitSigma, 0.01))
	return gaussianBlur(dbl, sigDiff)
}

func buildGaussianPyramid(base floatImg, nOctaves int) [][]floatImg {
	nLayers := siftOctaveLayers + 3
	sig := make([]float64, nLayers)
	sig[0] = siftSigma
	k := math.Pow(2.0, 1.0/float64(siftOctaveLayers))
	for i := 1; i < nLayers; i++ {
		sigPrev := math.Pow(k, float64(i-1)) * siftSigma
		sigTotal := sigPrev * k
		sig[i] = math.Sqrt(sigTotal*sigTotal - sigPrev*sigPrev)
	}

	pyr := make([][]floatImg, nOctaves)
	for o := 0; o < nOctaves; o++ {
		pyr[o] = make([]floatImg, nLayers)
		if o == 0 {
			pyr[o][0] = base
		} else {
			pyr[o][0] = downsample2x(pyr[o-1][siftOctaveLayers])
		}
		for i := 1; i < nLayers; i++ {
			pyr[o][i] = gaussianBlur(pyr[o][i-1], sig[i])
		}
	}
	return pyr
}

func buildDoGPyramid(gaussPyr [][]floatImg) [][]floatImg {
	dogPyr := make([][]floatImg, len(gaussPyr))
	for o, oct := range gaussPyr {
		dogPyr[o] = make([]floatImg, len(oct)-1)
		for i := 0; i < len(oct)-1; i++ {
			a, b := oct[i], oct[i+1]
			d := newFloatImg(a.w, a.h)
			for idx := range d.data {
				d.data[idx] = b.data[idx] - a.data[idx]
			}
			dogPyr[o][i] = d
		}
	}
	return dogPyr
}

func downsample2x(src floatImg) floatImg {
	nw, nh := src.w/2, src.h/2
	if nw < 1 {
		nw = 1
	}
	if nh < 1 {
		nh = 1
	}
	dst := newFloatImg(nw, nh)
	for y := 0; y < nh; y++ {
		sy := y * 2
		for x := 0; x < nw; x++ {
			dst.data[y*nw+x] = src.data[sy*src.w+x*2]
		}
	}
	return dst
}

func gaussianKernel1D(sigma float64) []float32 {
	radius := int(math.Ceil(3.0 * sigma))
	if radius < 1 {
		radius = 1
	}
	size := 2*radius + 1
	k := make([]float32, size)
	var sum float64
	denom := 2.0 * sigma * sigma
	for i := -radius; i <= radius; i++ {
		v := math.Exp(-float64(i*i) / denom)
		k[i+radius] = float32(v)
		sum += v
	}
	inv := float32(1.0 / sum)
	for i := range k {
		k[i] *= inv
	}
	return k
}

func gaussianBlur(src floatImg, sigma float64) floatImg {
	kern := gaussianKernel1D(sigma)
	radius := len(kern) / 2
	w, h := src.w, src.h
	tmp := newFloatImg(w, h)
	dst := newFloatImg(w, h)

	// Horizontal pass with edge replication.
	for y := 0; y < h; y++ {
		row := y * w
		for x := 0; x < w; x++ {
			var acc float32
			for k := -radius; k <= radius; k++ {
				xx := x + k
				if xx < 0 {
					xx = 0
				} else if xx >= w {
					xx = w - 1
				}
				acc += kern[k+radius] * src.data[row+xx]
			}
			tmp.data[row+x] = acc
		}
	}

	// Vertical pass with edge replication.
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			var acc float32
			for k := -radius; k <= radius; k++ {
				yy := y + k
				if yy < 0 {
					yy = 0
				} else if yy >= h {
					yy = h - 1
				}
				acc += kern[k+radius] * tmp.data[yy*w+x]
			}
			dst.data[y*w+x] = acc
		}
	}
	return dst
}

func findScaleSpaceExtrema(gaussPyr, dogPyr [][]floatImg) []rawKeypoint {
	prelimThresh := float32(0.5 * siftContrastThresh / float64(siftOctaveLayers))
	var kps []rawKeypoint

	for o := 0; o < len(dogPyr); o++ {
		dogOct := dogPyr[o]
		for i := 1; i <= siftOctaveLayers; i++ {
			prev, curr, next := dogOct[i-1], dogOct[i], dogOct[i+1]
			w, h := curr.w, curr.h
			if w <= 2*siftImgBorder || h <= 2*siftImgBorder {
				continue
			}

			for r := siftImgBorder; r < h-siftImgBorder; r++ {
				for c := siftImgBorder; c < w-siftImgBorder; c++ {
					val := curr.at(c, r)
					if val > -prelimThresh && val < prelimThresh {
						continue
					}
					if !isLocalExtremum(prev, curr, next, c, r, val) {
						continue
					}

					x, y, layer, scl, resp, ok := adjustLocalExtrema(dogOct, c, r, i)
					if !ok {
						continue
					}

					// Orientation assignment on the matching Gaussian image.
					hist := calcOrientationHist(gaussPyr[o][layer], int(math.Round(x)), int(math.Round(y)), scl)
					omax := float64(0)
					for _, v := range hist {
						if v > omax {
							omax = v
						}
					}
					magThresh := omax * siftOriPeakRatio
					for bin := 0; bin < siftOriHistBins; bin++ {
						left := (bin + siftOriHistBins - 1) % siftOriHistBins
						right := (bin + 1) % siftOriHistBins
						if hist[bin] > hist[left] && hist[bin] > hist[right] && hist[bin] >= magThresh {
							denom := hist[left] - 2.0*hist[bin] + hist[right]
							interp := float64(bin)
							if denom != 0 {
								interp += 0.5 * (hist[left] - hist[right]) / denom
							}
							if interp < 0 {
								interp += siftOriHistBins
							} else if interp >= siftOriHistBins {
								interp -= siftOriHistBins
							}
							angle := interp * (360.0 / float64(siftOriHistBins))
							kps = append(kps, rawKeypoint{
								x:      x,
								y:      y,
								octave: o,
								layer:  layer,
								scale:  scl,
								angle:  angle,
								resp:   resp,
							})
						}
					}
				}
			}
		}
	}
	return kps
}

func isLocalExtremum(prev, curr, next floatImg, c, r int, val float32) bool {
	if val > 0 {
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				if val < prev.at(c+dx, r+dy) || val < next.at(c+dx, r+dy) {
					return false
				}
				if (dx != 0 || dy != 0) && val < curr.at(c+dx, r+dy) {
					return false
				}
			}
		}
		return true
	}
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			if val > prev.at(c+dx, r+dy) || val > next.at(c+dx, r+dy) {
				return false
			}
			if (dx != 0 || dy != 0) && val > curr.at(c+dx, r+dy) {
				return false
			}
		}
	}
	return true
}

func adjustLocalExtrema(dogOct []floatImg, c, r, layer int) (x, y float64, outLayer int, scale, resp float64, ok bool) {
	w, h := dogOct[0].w, dogOct[0].h
	var xc, xr, xi float64

	step := 0
	for ; step < siftMaxInterpSteps; step++ {
		prev, img, next := dogOct[layer-1], dogOct[layer], dogOct[layer+1]

		dx := 0.5 * float64(img.at(c+1, r)-img.at(c-1, r))
		dy := 0.5 * float64(img.at(c, r+1)-img.at(c, r-1))
		ds := 0.5 * float64(next.at(c, r)-prev.at(c, r))

		v2 := 2.0 * float64(img.at(c, r))
		dxx := float64(img.at(c+1, r)+img.at(c-1, r)) - v2
		dyy := float64(img.at(c, r+1)+img.at(c, r-1)) - v2
		dss := float64(next.at(c, r)+prev.at(c, r)) - v2
		dxy := 0.25 * float64(img.at(c+1, r+1)-img.at(c-1, r+1)-img.at(c+1, r-1)+img.at(c-1, r-1))
		dxs := 0.25 * float64(next.at(c+1, r)-next.at(c-1, r)-prev.at(c+1, r)+prev.at(c-1, r))
		dys := 0.25 * float64(next.at(c, r+1)-next.at(c, r-1)-prev.at(c, r+1)+prev.at(c, r-1))

		ox, oy, os, solved := solve3x3(
			dxx, dxy, dxs, -dx,
			dxy, dyy, dys, -dy,
			dxs, dys, dss, -ds,
		)
		if !solved {
			return 0, 0, 0, 0, 0, false
		}
		xc, xr, xi = ox, oy, os
		if math.Abs(xc) < 0.5 && math.Abs(xr) < 0.5 && math.Abs(xi) < 0.5 {
			break
		}
		if math.Abs(xc) > 1e6 || math.Abs(xr) > 1e6 || math.Abs(xi) > 1e6 {
			return 0, 0, 0, 0, 0, false
		}

		c += int(math.Round(xc))
		r += int(math.Round(xr))
		layer += int(math.Round(xi))

		if layer < 1 || layer > siftOctaveLayers ||
			c < siftImgBorder || c >= w-siftImgBorder ||
			r < siftImgBorder || r >= h-siftImgBorder {
			return 0, 0, 0, 0, 0, false
		}
	}
	if step >= siftMaxInterpSteps {
		return 0, 0, 0, 0, 0, false
	}

	prev, img, next := dogOct[layer-1], dogOct[layer], dogOct[layer+1]
	dx := 0.5 * float64(img.at(c+1, r)-img.at(c-1, r))
	dy := 0.5 * float64(img.at(c, r+1)-img.at(c, r-1))
	ds := 0.5 * float64(next.at(c, r)-prev.at(c, r))
	contr := float64(img.at(c, r)) + 0.5*(dx*xc+dy*xr+ds*xi)
	if math.Abs(contr)*float64(siftOctaveLayers) < siftContrastThresh {
		return 0, 0, 0, 0, 0, false
	}

	// Reject edge responses using principal curvature ratio.
	v2 := 2.0 * float64(img.at(c, r))
	dxx := float64(img.at(c+1, r)+img.at(c-1, r)) - v2
	dyy := float64(img.at(c, r+1)+img.at(c, r-1)) - v2
	dxy := 0.25 * float64(img.at(c+1, r+1)-img.at(c-1, r+1)-img.at(c+1, r-1)+img.at(c-1, r-1))
	tr := dxx + dyy
	det := dxx*dyy - dxy*dxy
	if det <= 0 || tr*tr*siftEdgeThresh >= (siftEdgeThresh+1)*(siftEdgeThresh+1)*det {
		return 0, 0, 0, 0, 0, false
	}

	scl := siftSigma * math.Pow(2.0, (float64(layer)+xi)/float64(siftOctaveLayers))
	return float64(c) + xc, float64(r) + xr, layer, scl, contr, true
}

func solve3x3(
	a00, a01, a02, b0,
	a10, a11, a12, b1,
	a20, a21, a22, b2 float64,
) (x0, x1, x2 float64, ok bool) {
	det := a00*(a11*a22-a12*a21) - a01*(a10*a22-a12*a20) + a02*(a10*a21-a11*a20)
	if math.Abs(det) < 1e-12 {
		return 0, 0, 0, false
	}
	inv := 1.0 / det
	x0 = (b0*(a11*a22-a12*a21) - a01*(b1*a22-a12*b2) + a02*(b1*a21-a11*b2)) * inv
	x1 = (a00*(b1*a22-a12*b2) - b0*(a10*a22-a12*a20) + a02*(a10*b2-b1*a20)) * inv
	x2 = (a00*(a11*b2-b1*a21) - a01*(a10*b2-b1*a20) + b0*(a10*a21-a11*a20)) * inv
	return x0, x1, x2, true
}

func calcOrientationHist(img floatImg, cx, cy int, scl float64) [siftOriHistBins]float64 {
	sigma := siftOriSigFactor * scl
	radius := int(math.Round(siftOriRadiusFactor * sigma))
	expfScale := -1.0 / (2.0 * sigma * sigma)

	var raw [siftOriHistBins]float64
	for dy := -radius; dy <= radius; dy++ {
		y := cy + dy
		if y <= 0 || y >= img.h-1 {
			continue
		}
		for dx := -radius; dx <= radius; dx++ {
			x := cx + dx
			if x <= 0 || x >= img.w-1 {
				continue
			}
			gx := float64(img.at(x+1, y) - img.at(x-1, y))
			gy := float64(img.at(x, y-1) - img.at(x, y+1))
			mag := math.Hypot(gx, gy)
			w := math.Exp(float64(dx*dx+dy*dy) * expfScale)
			ang := math.Atan2(gy, gx) * (180.0 / math.Pi)
			if ang < 0 {
				ang += 360.0
			}
			bin := int(math.Round(ang*float64(siftOriHistBins)/360.0)) % siftOriHistBins
			if bin < 0 {
				bin += siftOriHistBins
			}
			raw[bin] += w * mag
		}
	}

	// OpenCV 5-tap circular smoothing [1, 4, 6, 4, 1] / 16.
	var smooth [siftOriHistBins]float64
	for i := 0; i < siftOriHistBins; i++ {
		im2 := (i + siftOriHistBins - 2) % siftOriHistBins
		im1 := (i + siftOriHistBins - 1) % siftOriHistBins
		ip1 := (i + 1) % siftOriHistBins
		ip2 := (i + 2) % siftOriHistBins
		smooth[i] = (raw[im2] + 4*raw[im1] + 6*raw[i] + 4*raw[ip1] + raw[ip2]) / 16.0
	}
	return smooth
}

func computeDescriptor(img floatImg, px, py, scl, angleDeg float64) [siftDescrDim]uint8 {
	const d = siftDescrWidth
	const n = siftDescrHistBins

	rad := angleDeg * (math.Pi / 180.0)
	cosT := math.Cos(rad)
	sinT := math.Sin(rad)

	histWidth := siftDescrScaleFactor * scl
	radius := int(math.Round(histWidth * math.Sqrt2 * float64(d+1) * 0.5))
	maxRad := int(math.Hypot(float64(img.w), float64(img.h)))
	if radius > maxRad {
		radius = maxRad
	}

	cosT /= histWidth
	sinT /= histWidth

	expScale := -1.0 / (float64(d*d) * 0.5)
	binsPerDeg := float64(n) / 360.0

	// Padded 3D histogram (d+2) x (d+2) x (n+2) for fast trilinear splatting.
	var hist [d + 2][d + 2][n + 2]float64

	cx := int(math.Round(px))
	cy := int(math.Round(py))

	for i := -radius; i <= radius; i++ {
		y := cy + i
		if y <= 0 || y >= img.h-1 {
			continue
		}
		for j := -radius; j <= radius; j++ {
			x := cx + j
			if x <= 0 || x >= img.w-1 {
				continue
			}

			cRot := float64(j)*cosT - float64(i)*sinT
			rRot := float64(j)*sinT + float64(i)*cosT
			rbin := rRot + float64(d)/2.0 - 0.5
			cbin := cRot + float64(d)/2.0 - 0.5

			if rbin <= -1.0 || rbin >= float64(d) || cbin <= -1.0 || cbin >= float64(d) {
				continue
			}

			gx := float64(img.at(x+1, y) - img.at(x-1, y))
			gy := float64(img.at(x, y-1) - img.at(x, y+1))
			mag := math.Hypot(gx, gy)
			ori := math.Atan2(gy, gx)*(180.0/math.Pi) - angleDeg
			for ori < 0 {
				ori += 360.0
			}
			for ori >= 360.0 {
				ori -= 360.0
			}
			obin := ori * binsPerDeg

			weight := math.Exp((cRot*cRot + rRot*rRot) * expScale)
			v := mag * weight

			r0 := int(math.Floor(rbin))
			c0 := int(math.Floor(cbin))
			o0 := int(math.Floor(obin))
			dr := rbin - float64(r0)
			dc := cbin - float64(c0)
			do := obin - float64(o0)

			if o0 < 0 {
				o0 += n
			}
			if o0 >= n {
				o0 -= n
			}

			// Trilinear interpolation into (r0+1, c0+1, o0).
			vR1 := v * dr
			vR0 := v - vR1
			vRC11 := vR1 * dc
			vRC10 := vR1 - vRC11
			vRC01 := vR0 * dc
			vRC00 := vR0 - vRC01

			vRCO111 := vRC11 * do
			vRCO110 := vRC11 - vRCO111
			vRCO101 := vRC10 * do
			vRCO100 := vRC10 - vRCO101
			vRCO011 := vRC01 * do
			vRCO010 := vRC01 - vRCO011
			vRCO001 := vRC00 * do
			vRCO000 := vRC00 - vRCO001

			ri, ci := r0+1, c0+1
			hist[ri][ci][o0] += vRCO000
			hist[ri][ci][o0+1] += vRCO001
			hist[ri][ci+1][o0] += vRCO010
			hist[ri][ci+1][o0+1] += vRCO011
			hist[ri+1][ci][o0] += vRCO100
			hist[ri+1][ci][o0+1] += vRCO101
			hist[ri+1][ci+1][o0] += vRCO110
			hist[ri+1][ci+1][o0+1] += vRCO111
		}
	}

	var vec [siftDescrDim]float64
	idx := 0
	var normSq float64
	for i := 0; i < d; i++ {
		for j := 0; j < d; j++ {
			hist[i+1][j+1][0] += hist[i+1][j+1][n]
			hist[i+1][j+1][1] += hist[i+1][j+1][n+1]
			for k := 0; k < n; k++ {
				val := hist[i+1][j+1][k]
				vec[idx] = val
				normSq += val * val
				idx++
			}
		}
	}

	thr := math.Sqrt(normSq) * siftDescrMagThresh
	normSq = 0
	for i := range vec {
		if vec[i] > thr {
			vec[i] = thr
		}
		normSq += vec[i] * vec[i]
	}

	scale := 512.0 / max(math.Sqrt(normSq), 1e-7)
	var out [siftDescrDim]uint8
	for i, v := range vec {
		q := int(math.Round(v * scale))
		if q < 0 {
			q = 0
		} else if q > 255 {
			q = 255
		}
		out[i] = uint8(q)
	}
	return out
}
