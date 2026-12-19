package sigfm

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
	"sort"
)

// SIGFM matching parameters matching goodix-fp-linux-dev/sigfm.
const (
	DefaultThreshold = 100

	distanceRatio = 0.75
	lengthTol     = 0.05
	angleTol      = 0.05
	minMatches    = 5
	maxRatioPairs = 160
	maxAngles     = 1500
)

type pt2i struct {
	x, y int
}

type pairMatch struct {
	p1    pt2i
	p2    pt2i
	ratio float64
}

type angleEntry struct {
	cosVal float64
	sinVal float64
}

// MatchScore computes the SIGFM pairwise geometric consistency score between
// a captured fingerprint template and an enrolled template.
// Returns 0 for rejection or a positive integer score (higher = stronger match).
func MatchScore(probe, enrolled *Template) int {
	if probe == nil || enrolled == nil {
		return 0
	}
	if len(probe.Keypoints) < minMatches || len(enrolled.Keypoints) < 2 {
		return 0
	}

	const ratioSq = distanceRatio * distanceRatio

	// Brute-force 2-NN with Lowe's ratio test.
	seen := make(map[[4]int]struct{}, len(probe.Keypoints))
	matches := make([]pairMatch, 0, 64)

	for i := range probe.Keypoints {
		d1 := &probe.Keypoints[i].Descriptor
		best1 := math.MaxInt
		best2 := math.MaxInt
		bestIdx := -1

		for j := range enrolled.Keypoints {
			dist := l2DistSq(d1, &enrolled.Keypoints[j].Descriptor)
			if dist < best1 {
				best2 = best1
				best1 = dist
				bestIdx = j
			} else if dist < best2 {
				best2 = dist
			}
		}

		if bestIdx < 0 || best2 == 0 {
			continue
		}
		if float64(best1) < ratioSq*float64(best2) {
			p1 := pt2i{x: int(probe.Keypoints[i].X), y: int(probe.Keypoints[i].Y)}
			p2 := pt2i{x: int(enrolled.Keypoints[bestIdx].X), y: int(enrolled.Keypoints[bestIdx].Y)}
			key := [4]int{p1.x, p1.y, p2.x, p2.y}
			if _, dup := seen[key]; dup {
				continue
			}
			seen[key] = struct{}{}
			matches = append(matches, pairMatch{
				p1:    p1,
				p2:    p2,
				ratio: float64(best1) / float64(best2),
			})
		}
	}

	if len(matches) < minMatches {
		return 0
	}

	// Keep the strongest Lowe-ratio matches so runtime stays tightly bounded
	// even on very dense high-keypoint captures.
	if len(matches) > maxRatioPairs {
		sort.Slice(matches, func(i, j int) bool {
			return matches[i].ratio < matches[j].ratio
		})
		matches = matches[:maxRatioPairs]
	}

	angles := make([]angleEntry, 0, len(matches)*2)
	for j := 0; j < len(matches); j++ {
		m1 := matches[j]
		for k := j + 1; k < len(matches); k++ {
			m2 := matches[k]

			v1x := float64(m1.p1.x - m2.p1.x)
			v1y := float64(m1.p1.y - m2.p1.y)
			v2x := float64(m1.p2.x - m2.p2.x)
			v2y := float64(m1.p2.y - m2.p2.y)

			len1 := math.Hypot(v1x, v1y)
			len2 := math.Hypot(v2x, v2y)
			if len1 < 1e-6 || len2 < 1e-6 {
				continue
			}

			minL, maxL := len1, len2
			if minL > maxL {
				minL, maxL = maxL, minL
			}
			if 1.0-minL/maxL <= lengthTol {
				prod := len1 * len2
				dot := clampUnit((v1x*v2x + v1y*v2y) / prod)
				cross := clampUnit((v1x*v2y - v1y*v2x) / prod)
				angles = append(angles, angleEntry{
					cosVal: math.Pi/2.0 + math.Asin(dot),
					sinVal: math.Acos(cross),
				})
				if len(angles) >= maxAngles {
					break
				}
			}
		}
		if len(angles) >= maxAngles {
			break
		}
	}

	if len(angles) < minMatches {
		return 0
	}

	count := 0
	for j := 0; j < len(angles); j++ {
		a1 := angles[j]
		for k := j + 1; k < len(angles); k++ {
			a2 := angles[k]
			if relDiff(a1.sinVal, a2.sinVal) <= angleTol && relDiff(a1.cosVal, a2.cosVal) <= angleTol {
				count++
			}
		}
	}
	return count
}

func l2DistSq(a, b *[siftDescrDim]uint8) int {
	sum := 0
	for i := 0; i < siftDescrDim; i++ {
		d := int(a[i]) - int(b[i])
		sum += d * d
	}
	return sum
}

func clampUnit(v float64) float64 {
	if v > 1.0 {
		return 1.0
	}
	if v < -1.0 {
		return -1.0
	}
	return v
}

func relDiff(a, b float64) float64 {
	minV, maxV := a, b
	if minV > maxV {
		minV, maxV = maxV, minV
	}
	if maxV <= 0 {
		return 0
	}
	return 1.0 - minV/maxV
}

const binaryMagic = "SGFM"
const binaryVersion uint16 = 1

// MarshalBinary serializes a Template into a compact binary format.
func (t *Template) MarshalBinary() ([]byte, error) {
	var buf bytes.Buffer
	buf.WriteString(binaryMagic)
	_ = binary.Write(&buf, binary.LittleEndian, binaryVersion)
	_ = binary.Write(&buf, binary.LittleEndian, uint32(len(t.Keypoints)))
	for i := range t.Keypoints {
		_ = binary.Write(&buf, binary.LittleEndian, t.Keypoints[i].X)
		_ = binary.Write(&buf, binary.LittleEndian, t.Keypoints[i].Y)
		buf.Write(t.Keypoints[i].Descriptor[:])
	}
	return buf.Bytes(), nil
}

// UnmarshalBinary deserializes a Template produced by MarshalBinary.
func UnmarshalBinary(data []byte) (*Template, error) {
	r := bytes.NewReader(data)
	var magic [4]byte
	if _, err := r.Read(magic[:]); err != nil || string(magic[:]) != binaryMagic {
		return nil, fmt.Errorf("invalid sigfm template magic")
	}
	var ver uint16
	if err := binary.Read(r, binary.LittleEndian, &ver); err != nil || ver != binaryVersion {
		return nil, fmt.Errorf("unsupported sigfm template version %d", ver)
	}
	var count uint32
	if err := binary.Read(r, binary.LittleEndian, &count); err != nil {
		return nil, fmt.Errorf("reading keypoint count: %w", err)
	}
	if count > 10000 {
		return nil, fmt.Errorf("unreasonable keypoint count %d", count)
	}
	kps := make([]Keypoint, count)
	for i := uint32(0); i < count; i++ {
		if err := binary.Read(r, binary.LittleEndian, &kps[i].X); err != nil {
			return nil, err
		}
		if err := binary.Read(r, binary.LittleEndian, &kps[i].Y); err != nil {
			return nil, err
		}
		if _, err := r.Read(kps[i].Descriptor[:]); err != nil {
			return nil, err
		}
	}
	return &Template{Keypoints: kps}, nil
}
